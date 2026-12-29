import { test } from 'node:test';
import assert from 'node:assert/strict';
import {
  MOTION_FRAME_SIZE, MOTION_PROTOCOL_VERSION, MOTION_FRAME_TYPE,
  MOTION_FLAG_DEADMAN, MOTION_FLAG_ENABLE, MOTION_FLAG_ESTOP,
  buildControlEvent, decodeMotionFrame, encodeMotionFrame, normalizeRole,
  roleAllows, sanitizeAxis,
} from './protocol.js';

test('motion frame is the fixed 36-byte little-endian ticket 13 wire format', () => {
  const bytes = encodeMotionFrame({
    sequence: 7, controlToken: 0xdeadbeef, senderMonoMs: 123456,
    linear: 0.25, steering: -0.5, angular: 0, gimbalPan: 0.125, gimbalTilt: -1,
    deadman: true, enable: true, estopRequest: false,
  });
  assert.equal(bytes.length, MOTION_FRAME_SIZE);
  assert.equal(bytes[0], MOTION_PROTOCOL_VERSION);
  assert.equal(bytes[1], MOTION_FRAME_TYPE);
  const view = new DataView(bytes.buffer);
  assert.equal(view.getUint16(2, true), MOTION_FLAG_DEADMAN | MOTION_FLAG_ENABLE);
  assert.equal(view.getUint32(4, true), 7);
  assert.equal(view.getUint32(8, true), 0xdeadbeef);
  assert.equal(view.getUint32(12, true), 123456);
  assert.equal(view.getFloat32(16, true), 0.25);
  assert.equal(view.getFloat32(20, true), -0.5);
  assert.equal(view.getFloat32(24, true), 0);
  assert.equal(view.getFloat32(28, true), 0.125);
  assert.equal(view.getFloat32(32, true), -1);
  const decoded = decodeMotionFrame(bytes);
  assert.equal(decoded.deadman, true);
  assert.equal(decoded.enable, true);
  assert.equal(decoded.estopRequest, false);
  assert.equal(decoded.controlToken, 0xdeadbeef);
});

test('estop request flag and axis safety are encoded without surprises', () => {
  const bytes = encodeMotionFrame({
    estopRequest: true, linear: 5, steering: -9, angular: Infinity, gimbalPan: NaN,
    gimbalTilt: undefined,
  });
  const view = new DataView(bytes.buffer);
  assert.equal(view.getUint16(2, true), MOTION_FLAG_ESTOP);
  assert.equal(view.getFloat32(16, true), 1);
  assert.equal(view.getFloat32(20, true), -1);
  assert.equal(view.getFloat32(24, true), 0);
  assert.equal(view.getFloat32(28, true), 0);
  assert.equal(view.getFloat32(32, true), 0);
  assert.equal(sanitizeAxis('bad'), 0);
  assert.equal(decodeMotionFrame(new Uint8Array(35)), null);
});

test('role gating mirrors the Data node role_allows matrix', () => {
  for (const role of ['viewer', 'operator', 'admin']) {
    assert.equal(roleAllows(role, 'status_request'), true);
    assert.equal(roleAllows(role, 'auth'), true);
  }
  assert.equal(roleAllows('none', 'status_request'), false);
  for (const type of [
    'takeover_request', 'release_request', 'recover_request', 'estop_request',
    'rearm_request', 'nav_goal_request', 'nav_cancel_request',
    'media_action_request',
  ]) {
    assert.equal(roleAllows('viewer', type), false, `viewer ${type}`);
    assert.equal(roleAllows('operator', type), true, `operator ${type}`);
    assert.equal(roleAllows('admin', type), true, `admin ${type}`);
  }
  assert.equal(roleAllows('viewer', 'force_release_request'), false);
  assert.equal(roleAllows('operator', 'force_release_request'), false);
  assert.equal(roleAllows('admin', 'force_release_request'), true);
  assert.equal(roleAllows('operator', 'unknown'), false);
  assert.equal(normalizeRole('admin'), 'admin');
  assert.equal(normalizeRole('root'), 'none');
});

test('control events carry common fields and whitelisted payloads', () => {
  const takeover = buildControlEvent('takeover_request', {
    sessionId: 'sid', requestId: 'r-1', force: true, linear: 1,
  });
  assert.deepEqual(takeover, {
    type: 'takeover_request', request_id: 'r-1', session_id: 'sid', force: true,
  });
  const recover = buildControlEvent('recover_request', {
    sessionId: 'sid', requestId: 'r-2', target: 'remote',
  });
  assert.equal(recover.target, 'remote');
  assert.throws(() => buildControlEvent('recover_request', {
    sessionId: 'sid', requestId: 'r-2', target: 'nav',
  }));
  assert.throws(() => buildControlEvent('takeover_request', { sessionId: 'sid' }));
  assert.throws(() => buildControlEvent('takeover_request', { requestId: 'r' }));
  const media = buildControlEvent('media_action_request', {
    sessionId: 'sid', requestId: 'm-1', action: 'retry', target: 'mpp',
  });
  assert.deepEqual(media, {
    type: 'media_action_request', request_id: 'm-1', session_id: 'sid',
    action: 'retry', target: 'mpp',
  });
  assert.deepEqual(buildControlEvent('media_action_request', {
    sessionId: 'sid', requestId: 'm-2', action: 'hold',
  }), {
    type: 'media_action_request', request_id: 'm-2', session_id: 'sid',
    action: 'hold', target: 'all',
  });
  assert.throws(() => buildControlEvent('media_action_request', {
    sessionId: 'sid', requestId: 'm-3', action: 'stop',
  }));
  assert.throws(() => buildControlEvent('media_action_request', {
    sessionId: 'sid', requestId: 'm-4', action: 'hold', target: 'can0',
  }));
  const auth = buildControlEvent('auth', {
    sessionId: 'sid', requestId: '', session_token: 'jwt-token',
  });
  assert.deepEqual(auth, {
    type: 'auth', request_id: '', session_id: 'sid', session_token: 'jwt-token',
  });
  const estop = buildControlEvent('estop_request', {
    sessionId: 'sid', requestId: 'r-3', reason: 'web',
  });
  assert.equal(estop.reason, 'web');
});

test('nav goal events validate map frame, waypoint count and finite fields', () => {
  const goal = buildControlEvent('nav_goal_request', {
    sessionId: 'sid', requestId: 'nav-1', frame_id: 'map',
    poses: [{ x: 1, y: 2 }, { x: 3, y: 4, yaw: 1.5 }],
  });
  assert.deepEqual(goal.poses, [
    { x: 1, y: 2 }, { x: 3, y: 4, yaw: 1.5 },
  ]);
  assert.equal(goal.frame_id, 'map');
  assert.throws(() => buildControlEvent('nav_goal_request', {
    sessionId: 'sid', requestId: 'nav-2', frame_id: 'odom', poses: [{ x: 0, y: 0 }],
  }));
  assert.throws(() => buildControlEvent('nav_goal_request', {
    sessionId: 'sid', requestId: 'nav-3', frame_id: 'map', poses: [],
  }));
  const tooMany = Array.from({ length: 65 }, () => ({ x: 0, y: 0 }));
  assert.throws(() => buildControlEvent('nav_goal_request', {
    sessionId: 'sid', requestId: 'nav-4', frame_id: 'map', poses: tooMany,
  }));
});
