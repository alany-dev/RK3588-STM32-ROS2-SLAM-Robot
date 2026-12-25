// AV leg: one recvonly video + sendrecv audio transceiver and the reliable
// ordered `av-control` DataChannel (tickets 11/12).  The browser never creates
// `av-perception` here; ticket 17 adds perception rendering.

import { PeerLink } from './peer-link.js';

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
    };
    this.control = null;
    this.audioTransceiver = null;
    this.videoTransceiver = null;
  }

  configure(pc) {
    this.control = null;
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
    control.onmessage = (event) => {
      let message;
      try {
        message = JSON.parse(event.data);
      } catch (error) {
        return;
      }
      this.callbacks.onControlMessage?.(message);
    };
  }

  get controlOpen() {
    return Boolean(this.control && this.control.readyState === 'open');
  }

  sendControl(payload) {
    const channel = this.control;
    if (!channel || channel.readyState !== 'open') return false;
    try {
      channel.send(JSON.stringify(payload));
      return true;
    } catch (error) {
      return false;
    }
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
