// Data leg: `control` (reliable JSON), `motion` (unreliable unordered 36-byte
// frames), `telemetry-state` (unreliable JSON) and `telemetry-map` (reliable
// binary chunks).  The robot never creates the DataChannels itself, so all
// four must exist before the offer (ticket 13/14).

import { PeerLink } from './peer-link.js';

export class DataLink extends PeerLink {
  constructor({
    sendOffer,
    sendCandidate,
    onStateChange,
    onError,
    onBye,
    onRebuild,
    onNotice,
    onChannel,
    onControlMessage,
    onTelemetryState,
    onMapChunk,
  }) {
    super({
      endpoint: 'data',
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
      onChannel, onControlMessage, onTelemetryState, onMapChunk,
    };
    this.control = null;
    this.motion = null;
    this.telemetryState = null;
    this.telemetryMap = null;
  }

  configure(pc) {
    this.control = null;
    this.motion = null;
    this.telemetryState = null;
    this.telemetryMap = null;
    const control = pc.createDataChannel('control', { ordered: true });
    const motion = pc.createDataChannel('motion', {
      ordered: false,
      maxRetransmits: 0,
    });
    const telemetryState = pc.createDataChannel('telemetry-state', {
      ordered: false,
      maxRetransmits: 0,
    });
    const telemetryMap = pc.createDataChannel('telemetry-map', { ordered: true });
    motion.binaryType = 'arraybuffer';
    telemetryMap.binaryType = 'arraybuffer';
    this.control = control;
    this.motion = motion;
    this.telemetryState = telemetryState;
    this.telemetryMap = telemetryMap;
    const report = (label, channel) => {
      channel.onopen = () => this.callbacks.onChannel?.(label, 'open');
      channel.onclose = () => this.callbacks.onChannel?.(label, 'closed');
      channel.onerror = () => { /* close event follows */ };
    };
    report('control', control);
    report('motion', motion);
    report('telemetry-state', telemetryState);
    report('telemetry-map', telemetryMap);
    control.onmessage = (event) => {
      let message;
      try {
        message = JSON.parse(event.data);
      } catch (error) {
        return;
      }
      this.callbacks.onControlMessage?.(message);
    };
    telemetryState.onmessage = (event) => {
      let message;
      try {
        message = JSON.parse(event.data);
      } catch (error) {
        return;
      }
      this.callbacks.onTelemetryState?.(message);
    };
    telemetryMap.onmessage = (event) => {
      this.callbacks.onMapChunk?.(event.data);
    };
  }

  get controlOpen() {
    return Boolean(this.control && this.control.readyState === 'open');
  }

  get motionOpen() {
    return Boolean(this.motion && this.motion.readyState === 'open');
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

  sendMotion(bytes) {
    const channel = this.motion;
    if (!channel || channel.readyState !== 'open') return false;
    try {
      channel.send(bytes);
      return true;
    } catch (error) {
      return false;
    }
  }
}
