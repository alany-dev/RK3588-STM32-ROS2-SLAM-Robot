import { test } from 'node:test';
import assert from 'node:assert/strict';
import { AvLink } from './av-link.js';
import { DataLink } from './data-link.js';

// The link subclasses add channel-specific callbacks; they must merge them
// into PeerLink's callback bag instead of replacing onStateChange/onRebuild.
test('AvLink keeps the shared PeerLink callbacks', () => {
  const state = () => {};
  const track = () => {};
  const control = () => {};
  const link = new AvLink({
    sendOffer: () => {},
    sendCandidate: () => {},
    onStateChange: state,
    onError: () => {},
    onBye: () => {},
    onRebuild: () => {},
    onNotice: () => {},
    onTrack: track,
    onControlOpen: () => {},
    onControlClose: () => {},
    onControlMessage: control,
  });
  assert.equal(link.callbacks.onStateChange, state);
  assert.equal(link.callbacks.onTrack, track);
  assert.equal(link.callbacks.onControlMessage, control);
  assert.equal(typeof link.callbacks.onRebuild, 'function');
  assert.equal(typeof link.callbacks.onError, 'function');
  assert.equal(link.endpoint, 'av');
});

test('DataLink keeps the shared PeerLink callbacks', () => {
  const state = () => {};
  const control = () => {};
  const telemetry = () => {};
  const link = new DataLink({
    sendOffer: () => {},
    sendCandidate: () => {},
    onStateChange: state,
    onError: () => {},
    onBye: () => {},
    onRebuild: () => {},
    onNotice: () => {},
    onChannel: () => {},
    onControlMessage: control,
    onTelemetryState: telemetry,
    onMapChunk: () => {},
  });
  assert.equal(link.callbacks.onStateChange, state);
  assert.equal(link.callbacks.onControlMessage, control);
  assert.equal(link.callbacks.onTelemetryState, telemetry);
  assert.equal(typeof link.callbacks.onRebuild, 'function');
  assert.equal(typeof link.callbacks.onError, 'function');
  assert.equal(link.endpoint, 'data');
});
