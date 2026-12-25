// Same-origin signalling WebSocket client for the console.  No signalling URL,
// TURN credential or robot address is hardcoded: the URL comes from the page's
// own origin and ICE servers come from the authenticated `ready` message.

export function defaultSignalingUrl(locationObject = globalThis.location) {
  if (!locationObject || !locationObject.host) return '';
  const protocol = locationObject.protocol === 'https:' ? 'wss:' : 'ws:';
  return `${protocol}//${locationObject.host}/ws`;
}

const OPEN = 1;

export class SignalingClient {
  constructor({
    url,
    WebSocketClass = globalThis.WebSocket,
    onReady,
    onEndpointStatus,
    onRelay,
    onError,
    onClose,
    onStateChange,
    nowFn = () => Date.now(),
    setTimeoutFn = (...args) => setTimeout(...args),
    clearTimeoutFn = (handle) => clearTimeout(handle),
    autoRefresh = true,
  } = {}) {
    this.url = url || defaultSignalingUrl();
    this.WebSocketClass = WebSocketClass;
    this.callbacks = { onReady, onEndpointStatus, onRelay, onError, onClose, onStateChange };
    this.nowFn = nowFn;
    this.setTimeoutFn = setTimeoutFn;
    this.clearTimeoutFn = clearTimeoutFn;
    this.autoRefresh = autoRefresh;
    this.ws = null;
    this.state = 'disconnected';
    this.params = {};
    this.token = null;
    this.tokenExpiresAt = 0;
    this.refreshTimer = null;
    this.helloReceived = false;
  }

  #setState(state) {
    this.state = state;
    this.callbacks.onStateChange?.(state);
  }

  #send(payload) {
    const socket = this.ws;
    if (!socket || socket.readyState !== OPEN) return false;
    try {
      socket.send(JSON.stringify(payload));
      return true;
    } catch (error) {
      return false;
    }
  }

  connect({ pairingCode = null, sessionToken = null } = {}) {
    this.disconnect();
    this.params = { pairingCode, sessionToken };
    this.helloReceived = false;
    this.#setState('connecting');
    let socket;
    try {
      socket = new this.WebSocketClass(this.url);
    } catch (error) {
      this.#setState('failed');
      this.callbacks.onError?.({ type: 'error', error: 'websocket_failed', message: String(error) });
      return;
    }
    this.ws = socket;
    socket.onopen = () => {
      if (this.ws !== socket) return;
      this.#setState('authenticating');
      this.#send({ type: 'hello' });
    };
    socket.onmessage = (event) => {
      if (this.ws !== socket) return;
      this.handleMessage(event.data);
    };
    socket.onerror = () => {
      // The close event that follows is authoritative for reconnect logic.
    };
    socket.onclose = (event) => {
      if (this.ws !== socket) return;
      this.ws = null;
      this.#clearRefreshTimer();
      this.#setState('closed');
      this.callbacks.onClose?.(event);
    };
  }

  handleMessage(raw) {
    let message;
    try {
      message = JSON.parse(raw);
    } catch (error) {
      return;
    }
    if (!message || typeof message !== 'object') return;
    switch (message.type) {
      case 'hello': {
        this.helloReceived = true;
        if (this.params.pairingCode) {
          this.#send({ type: 'auth', pairing_code: this.params.pairingCode });
        } else if (this.params.sessionToken) {
          this.#send({ type: 'auth', session_token: this.params.sessionToken });
        } else {
          this.callbacks.onError?.({ type: 'error', error: 'unauthorized', message: 'missing pairing code' });
        }
        break;
      }
      case 'ready': {
        this.token = typeof message.token === 'string' ? message.token : this.token;
        this.tokenExpiresAt = Number(message.token_expires_at) || 0;
        this.#setState('ready');
        this.#scheduleRefresh();
        this.callbacks.onReady?.(message);
        break;
      }
      case 'ping': {
        this.#send({ type: 'pong', ts: message.ts });
        break;
      }
      case 'endpoint_status': {
        this.callbacks.onEndpointStatus?.(
          Array.isArray(message.endpoints) ? message.endpoints : [], message);
        break;
      }
      case 'answer':
      case 'candidate':
      case 'bye':
      case 'ice_restart_result': {
        this.callbacks.onRelay?.(message);
        break;
      }
      case 'error': {
        this.callbacks.onError?.({
          type: 'error',
          error: message.error || 'error',
          message: message.message || '',
        });
        break;
      }
      default:
        break;
    }
  }

  refreshToken() {
    if (!this.token) return false;
    return this.#send({ type: 'auth', session_token: this.token });
  }

  #clearRefreshTimer() {
    if (this.refreshTimer !== null) {
      this.clearTimeoutFn(this.refreshTimer);
      this.refreshTimer = null;
    }
  }

  #scheduleRefresh() {
    if (!this.autoRefresh) return;
    this.#clearRefreshTimer();
    if (!this.token || !this.tokenExpiresAt) return;
    const remainingMs = this.tokenExpiresAt * 1000 - this.nowFn();
    // Refresh one minute before expiry; the server mints a fresh 15-minute JWT
    // bound to the same session and role.
    const delayMs = Math.max(1000, remainingMs - 60_000);
    this.refreshTimer = this.setTimeoutFn(() => {
      this.refreshTimer = null;
      this.refreshToken();
    }, delayMs);
  }

  sendOffer(endpoint, sdp, { iceRestart = false } = {}) {
    const message = { type: 'offer', endpoint, sdp };
    if (iceRestart) message.ice_restart = true;
    return this.#send(message);
  }

  sendCandidate(endpoint, candidate, mid) {
    const message = { type: 'candidate', endpoint, candidate };
    if (mid) message.mid = mid;
    return this.#send(message);
  }

  disconnect() {
    this.#clearRefreshTimer();
    const socket = this.ws;
    this.ws = null;
    if (socket) {
      socket.onopen = null;
      socket.onmessage = null;
      socket.onerror = null;
      socket.onclose = null;
      try { socket.close(); } catch (error) { /* already closed */ }
    }
  }

  get isOpen() {
    return this.ws !== null && this.ws.readyState === OPEN;
  }
}
