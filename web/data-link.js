// Data leg: `control` (reliable JSON), `motion` (unreliable unordered 36-byte
// frames), `telemetry-state` (unreliable JSON) and `telemetry-map` (reliable
// binary chunks).  The robot never creates the DataChannels itself, so all
// four must exist before the offer (ticket 13/14).

import {
  PeerLink, channelIsOpen, jsonMessageHandler, sendChannelBytes, sendChannelJson,
} from './peer-link.js';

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
    control.onmessage = jsonMessageHandler((message) => {
      this.callbacks.onControlMessage?.(message);
    });
    telemetryState.onmessage = jsonMessageHandler((message) => {
      this.callbacks.onTelemetryState?.(message);
    });
    telemetryMap.onmessage = (event) => {
      this.callbacks.onMapChunk?.(event.data);
    };
  }

  get controlOpen() {
    return channelIsOpen(this.control);
  }

  get motionOpen() {
    return channelIsOpen(this.motion);
  }

  sendControl(payload) {
    return sendChannelJson(this.control, payload);
  }

  sendMotion(bytes) {
    return sendChannelBytes(this.motion, bytes);
  }
}
