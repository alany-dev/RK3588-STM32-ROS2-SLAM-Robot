// Shared RTCPeerConnection lifecycle for the AV and Data legs.  Both legs are
// offered by the browser using the same authenticated signalling session;
// libdatachannel 0.24.1 cannot renegotiate a live PC, so a failed/disconnected
// connection is rebuilt with a fresh offer on the same session (the robot
// closes the old session and answers the new one, radiating a new IDR).

export function channelIsOpen(channel) {
  return Boolean(channel && channel.readyState === 'open');
}

export function sendChannelJson(channel, payload) {
  if (!channelIsOpen(channel)) return false;
  try {
    channel.send(JSON.stringify(payload));
    return true;
  } catch (error) {
    return false;
  }
}

export function sendChannelBytes(channel, bytes) {
  if (!channelIsOpen(channel)) return false;
  try {
    channel.send(bytes);
    return true;
  } catch (error) {
    return false;
  }
}

export function jsonMessageHandler(handler) {
  return (event) => {
    let message;
    try {
      message = JSON.parse(event.data);
    } catch (error) {
      return;
    }
    handler(message);
  };
}

function normalizeIceServers(servers) {
  if (!Array.isArray(servers)) return [];
  const result = [];
  for (const entry of servers) {
    if (!entry || !entry.urls) continue;
    if (typeof entry.username === 'string' || typeof entry.credential === 'string') {
      result.push({
        urls: entry.urls,
        username: entry.username,
        credential: entry.credential,
      });
    } else {
      result.push({ urls: entry.urls });
    }
  }
  return result;
}

export class PeerLink {
  constructor({
    endpoint,
    sendOffer,
    sendCandidate,
    onStateChange,
    onError,
    onBye,
    onRebuild,
    onNotice,
  }) {
    this.endpoint = endpoint;
    this.sendOffer = sendOffer;
    this.sendCandidate = sendCandidate;
    this.callbacks = { onStateChange, onError, onBye, onRebuild, onNotice };
    this.pc = null;
    this.iceServers = [];
    this.generation = 0;
    this.closed = false;
    this.started = false;
    this.remoteDescriptionSet = false;
    this.pendingCandidates = [];
    this.rebuildTimer = null;
    this.disconnectTimer = null;
    this.rebuildAttempts = 0;
    this.lastConnectionState = 'new';
    this.lastBye = null;
  }

  async start(iceServers) {
    this.closed = false;
    this.started = true;
    this.iceServers = normalizeIceServers(iceServers);
    this.rebuildAttempts = 0;
    await this.#createPeer('initial');
  }

  async #createPeer(reason) {
    if (this.closed) return;
    const generation = ++this.generation;
    this.#teardownPeer();
    this.remoteDescriptionSet = false;
    this.pendingCandidates = [];
    let pc;
    try {
      pc = new RTCPeerConnection({ iceServers: this.iceServers });
    } catch (error) {
      this.callbacks.onError?.('peer_create_failed', error);
      return;
    }
    this.pc = pc;
    this.lastConnectionState = pc.connectionState || 'new';
    pc.onicecandidate = (event) => {
      if (generation !== this.generation || !event.candidate) return;
      this.sendCandidate(
        this.endpoint, event.candidate.candidate,
        event.candidate.sdpMid || undefined);
    };
    pc.onconnectionstatechange = () => {
      if (generation !== this.generation) return;
      this.#handleConnectionState(pc);
    };
    pc.oniceconnectionstatechange = () => {
      if (generation !== this.generation) return;
      if (pc.iceConnectionState === 'failed') {
        this.#scheduleRebuild('ice_failed', 100);
      }
    };
    try {
      this.configure(pc, generation);
    } catch (error) {
      this.callbacks.onError?.('configure_failed', error);
      this.#scheduleRebuild('configure_failed', 500);
      return;
    }
    await this.#offer(false);
    this.callbacks.onNotice?.(`${this.endpoint} peer ${reason}`);
  }

  // Subclasses add transceivers/DataChannels and attach incoming handlers.
  configure() {}

  async #offer(iceRestart) {
    const pc = this.pc;
    if (!pc) return;
    try {
      const offer = await pc.createOffer(iceRestart ? { iceRestart: true } : undefined);
      if (this.pc !== pc) return;
      await pc.setLocalDescription(offer);
      if (this.pc !== pc) return;
      this.sendOffer(this.endpoint, pc.localDescription.sdp, { iceRestart });
    } catch (error) {
      this.callbacks.onError?.('offer_failed', error);
      this.#scheduleRebuild('offer_failed', 1000);
    }
  }

  #handleConnectionState(pc) {
    const state = pc.connectionState;
    this.lastConnectionState = state;
    this.callbacks.onStateChange?.(state, this.endpoint);
    if (state === 'connected') {
      this.rebuildAttempts = 0;
      if (this.disconnectTimer !== null) {
        clearTimeout(this.disconnectTimer);
        this.disconnectTimer = null;
      }
    } else if (state === 'failed') {
      this.#scheduleRebuild('connection_failed', 200);
    } else if (state === 'disconnected' && this.disconnectTimer === null) {
      this.disconnectTimer = setTimeout(() => {
        this.disconnectTimer = null;
        if (this.pc === pc && pc.connectionState !== 'connected') {
          this.#scheduleRebuild('disconnected', 0);
        }
      }, 1500);
    }
  }

  async handleSignal(message) {
    if (!message || !this.pc) return;
    if (message.endpoint && message.endpoint !== this.endpoint) return;
    const pc = this.pc;
    if (message.type === 'answer') {
      try {
        await pc.setRemoteDescription({ type: 'answer', sdp: message.sdp });
      } catch (error) {
        this.callbacks.onError?.('answer_failed', error);
        this.#scheduleRebuild('answer_failed', 300);
        return;
      }
      if (this.pc !== pc) return;
      this.remoteDescriptionSet = true;
      await this.#flushCandidates();
    } else if (message.type === 'candidate') {
      const candidate = {
        candidate: message.candidate,
        sdpMid: message.mid || undefined,
      };
      if (this.remoteDescriptionSet) {
        try { await pc.addIceCandidate(candidate); } catch (error) { /* renegotiation in flight */ }
      } else {
        this.pendingCandidates.push(candidate);
      }
    } else if (message.type === 'bye') {
      this.lastBye = message;
      this.callbacks.onBye?.(message);
    } else if (message.type === 'ice_restart_result') {
      if (message.ok === false || message.fallback === 'full_rebuild') {
        this.callbacks.onNotice?.(`${this.endpoint} ICE restart rejected (${message.reason || 'unsupported'}); rebuilding`);
        this.rebuild('ice_restart_fallback');
      }
    }
  }

  async #flushCandidates() {
    while (this.pc && this.pendingCandidates.length > 0) {
      const candidate = this.pendingCandidates.shift();
      try { await this.pc.addIceCandidate(candidate); } catch (error) { /* stale candidate */ }
    }
  }

  rebuild(reason = 'manual') {
    if (this.closed) return;
    this.#scheduleRebuild(reason, 0);
  }

  #scheduleRebuild(reason, delayMs) {
    if (this.closed || this.rebuildTimer !== null) return;
    this.rebuildTimer = setTimeout(async () => {
      this.rebuildTimer = null;
      if (this.closed) return;
      this.rebuildAttempts += 1;
      this.callbacks.onRebuild?.(reason);
      try {
        await this.#createPeer(reason);
      } catch (error) {
        this.callbacks.onError?.('rebuild_failed', error);
        this.#scheduleRebuild(reason, Math.min(5000, 1000 * this.rebuildAttempts));
      }
    }, Math.max(0, delayMs || 0));
  }

  #teardownPeer() {
    if (this.disconnectTimer !== null) {
      clearTimeout(this.disconnectTimer);
      this.disconnectTimer = null;
    }
    const pc = this.pc;
    if (!pc) return;
    this.pc = null;
    pc.onicecandidate = null;
    pc.onconnectionstatechange = null;
    pc.oniceconnectionstatechange = null;
    try { pc.close(); } catch (error) { /* already closed */ }
  }

  close() {
    if (this.closed) return;
    this.closed = true;
    this.started = false;
    this.generation += 1;
    if (this.rebuildTimer !== null) {
      clearTimeout(this.rebuildTimer);
      this.rebuildTimer = null;
    }
    this.#teardownPeer();
    this.callbacks.onStateChange?.('closed', this.endpoint);
  }

  get connectionState() {
    return this.pc ? this.pc.connectionState : 'closed';
  }
}
