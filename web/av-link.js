// AV leg: one recvonly video + sendrecv audio transceiver, the reliable
// ordered `av-control` DataChannel (tickets 11/12) and the unreliable unordered
// latest-only `av-perception` DataChannel (ticket 17 rendering; producer in
// ticket 20).

import {
  PeerLink, channelIsOpen, jsonMessageHandler, sendChannelJson,
} from './peer-link.js';

export class AvLink extends PeerLink {
  constructor({
    sendOffer,
    sendCandidate,
    onStateChange,
    onError,
    onBye,
    onRebuild,
    onNotice,
    onTrack,
    onControlOpen,
    onControlClose,
    onControlMessage,
    onPerceptionOpen,
    onPerceptionClose,
    onPerceptionMessage,
  }) {
    super({
      endpoint: 'av',
      sendOffer,
      sendCandidate,
      onStateChange,
      onError,
      onBye,
      onRebuild,
      onNotice,
    });
    this.callbacks = {
      ...this.callbacks,
      onTrack, onControlOpen, onControlClose, onControlMessage,
      onPerceptionOpen, onPerceptionClose, onPerceptionMessage,
    };
    this.control = null;
    this.perception = null;
    this.audioTransceiver = null;
    this.videoTransceiver = null;
  }

  configure(pc) {
    this.control = null;
    this.perception = null;
    this.audioTransceiver = null;
    this.videoTransceiver = pc.addTransceiver('video', { direction: 'recvonly' });
    // sendrecv keeps an audio m-line in the offer so the robot can send its
    // Opus track; a microphone track is attached later with replaceTrack only
    // when an operator enables PTT/full-duplex.
    this.audioTransceiver = pc.addTransceiver('audio', { direction: 'sendrecv' });
    pc.ontrack = (event) => this.callbacks.onTrack?.(event.track, event);
    const control = pc.createDataChannel('av-control', { ordered: true });
    this.control = control;
    control.onopen = () => this.callbacks.onControlOpen?.();
    control.onclose = () => this.callbacks.onControlClose?.();
    control.onerror = () => { /* close event follows */ };
    control.onmessage = jsonMessageHandler((message) => {
      this.callbacks.onControlMessage?.(message);
    });
    // The robot never creates av-perception itself; the browser offers it
    // unreliable/unordered (latest-only) so stale perception frames can be
    // dropped without blocking video.  Older AV nodes close unknown channels,
    // which is a harmless "perception unavailable" state.
    const perception = pc.createDataChannel('av-perception', {
      ordered: false,
      maxRetransmits: 0,
    });
    perception.binaryType = 'arraybuffer';
    this.perception = perception;
    perception.onopen = () => this.callbacks.onPerceptionOpen?.();
    perception.onclose = () => this.callbacks.onPerceptionClose?.();
    perception.onerror = () => { /* close event follows */ };
    perception.onmessage = (event) => {
      const data = event.data;
      if (data instanceof ArrayBuffer) {
        this.callbacks.onPerceptionMessage?.(data);
      } else if (ArrayBuffer.isView(data)) {
        this.callbacks.onPerceptionMessage?.(
          data.buffer.slice(data.byteOffset, data.byteOffset + data.byteLength));
      }
    };
  }

  get controlOpen() {
    return channelIsOpen(this.control);
  }

  get perceptionOpen() {
    return channelIsOpen(this.perception);
  }

  sendControl(payload) {
    return sendChannelJson(this.control, payload);
  }

  async setMicrophoneTrack(track) {
    if (!this.audioTransceiver || !this.audioTransceiver.sender) return false;
    try {
      await this.audioTransceiver.sender.replaceTrack(track);
      return true;
    } catch (error) {
      return false;
    }
  }
}
