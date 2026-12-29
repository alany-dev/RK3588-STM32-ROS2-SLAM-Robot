import { test } from 'node:test';
import assert from 'node:assert/strict';
import {
  applyTelemetryState, authorityLabel, describeEStopBanner, describeReason,
  deriveCapabilities, formatBitrate, formatOsdLines, isNavIdle,
  mergeControlState,
} from './console-model.js';

const base = {
  role: 'operator', controlReady: true, motionReady: true, avControlReady: true,
  audioEnabled: true, sessionId: 'sid', controlToken: 9, focused: true, visible: true,
  state: {
    authority_mode: 'AUTO', active_controller_id: '', estop_latched: false,
    motion_armed: true, nav_goal_state: 'idle',
  },
};

test('viewer is read-only for every control action but can view', () => {
  const caps = deriveCapabilities({ ...base, role: 'viewer' });
  assert.equal(caps.canControl, false);
  for (const key of [
    'canTakeover', 'canRelease', 'canSendMotion', 'canEstop', 'canRearm',
    'canRecover', 'canForceRelease', 'canNavCommand', 'canAudioControl',
  ]) {
    assert.equal(caps[key], false, key);
  }
  assert.equal(caps.takeoverReason, '当前角色只读');
  assert.equal(caps.audioReason, '当前角色只读');
});

test('operator can take over and navigate only in AUTO with armed motion', () => {
  const auto = deriveCapabilities(base);
  assert.equal(auto.canTakeover, true);
  assert.equal(auto.canNavCommand, true);
  assert.equal(auto.canEstop, true);
  assert.equal(auto.canRearm, true);
  assert.equal(auto.canRelease, false);
  assert.equal(auto.canSendMotion, false);
  assert.equal(auto.canRecover, false);
  assert.equal(auto.canForceRelease, false);
  const disarmed = deriveCapabilities({
    ...base, state: { ...base.state, motion_armed: false },
  });
  assert.equal(disarmed.canTakeover, false);
  assert.equal(disarmed.canNavCommand, false);
  assert.equal(disarmed.takeoverReason, '运动未重新武装');
  const navBusy = deriveCapabilities({
    ...base, state: { ...base.state, nav_goal_state: 'navigating' },
  });
  assert.equal(navBusy.canNavCommand, false);
  assert.match(navBusy.navReason, /活动 Nav2 目标/);
});

test('REMOTE motion requires the active controller, token, armed motion, focus and visibility', () => {
  const owned = {
    ...base,
    state: { ...base.state, authority_mode: 'REMOTE', active_controller_id: 'sid' },
  };
  const caps = deriveCapabilities(owned);
  assert.equal(caps.ownsControl, true);
  assert.equal(caps.canSendMotion, true);
  assert.equal(caps.canRelease, true);
  assert.equal(caps.canTakeover, false);
  assert.equal(caps.canNavCommand, false);
  assert.equal(deriveCapabilities({ ...owned, controlToken: 0 }).canSendMotion, false);
  assert.equal(deriveCapabilities({ ...owned, focused: false }).canSendMotion, false);
  assert.equal(deriveCapabilities({ ...owned, visible: false }).canSendMotion, false);
  const other = deriveCapabilities({
    ...owned, sessionId: 'other',
  });
  assert.equal(other.canSendMotion, false);
  assert.equal(other.canRelease, false);
  assert.equal(other.canTakeover, false);
  assert.match(other.motionReason, /不是活跃控制端/);
});

test('SAFE_STOP recovery and a REMOTE state without an active controller are explicit', () => {
  const safe = deriveCapabilities({
    ...base, state: { ...base.state, authority_mode: 'SAFE_STOP' },
  });
  assert.equal(safe.canRecover, true);
  assert.equal(safe.canTakeover, false);
  assert.equal(safe.canNavCommand, false);
  assert.equal(safe.canSendMotion, false);
  const residual = deriveCapabilities({
    ...base, state: { ...base.state, authority_mode: 'REMOTE', active_controller_id: '' },
  });
  assert.equal(residual.canTakeover, true);
  assert.equal(residual.canSendMotion, false);
  const waiting = deriveCapabilities({
    ...base, role: 'admin', state: { ...base.state, authority_mode: 'WAITING_FOR_NAV2_CANCEL' },
  });
  assert.equal(waiting.canForceRelease, true);
  assert.equal(waiting.canTakeover, false);
});

test('E-stop latches all motion and needs local release before re-arm', () => {
  const caps = deriveCapabilities({
    ...base,
    state: { ...base.state, estop_latched: true, motion_armed: false },
  });
  assert.equal(caps.canEstop, true);
  assert.equal(caps.canTakeover, false);
  assert.equal(caps.canRearm, false);
  assert.equal(caps.canRecover, false);
  assert.equal(caps.canNavCommand, false);
  assert.equal(caps.takeoverReason, 'E-stop 已锁存，需先解除');
  assert.equal(caps.canAudioControl, true);
  assert.equal(deriveCapabilities({
    ...base, avControlReady: false,
    state: { ...base.state, estop_latched: true },
  }).canAudioControl, false);
  assert.equal(deriveCapabilities({ ...base, audioEnabled: false }).canAudioControl, false);
});

test('nav cancel/edit capability and active-goal input are gated independently', () => {
  const idle = deriveCapabilities(base);
  assert.equal(idle.canEditNav, true);
  assert.equal(idle.canNavCancel, false);
  assert.equal(idle.navCancelReason, '没有活动 Nav2 目标');
  const active = deriveCapabilities({
    ...base,
    state: { ...base.state, nav_goal_state: 'active' },
  });
  assert.equal(active.canNavCommand, false);
  assert.equal(active.canNavCancel, true);
  assert.equal(active.navCancelReason, '');
  const telemetryActive = deriveCapabilities({ ...base, navGoalActive: true });
  assert.equal(telemetryActive.canNavCommand, false);
  assert.equal(telemetryActive.canNavCancel, true);
  const viewer = deriveCapabilities({ ...base, role: 'viewer' });
  assert.equal(viewer.canEditNav, false);
  assert.equal(viewer.editNavReason, '当前角色只读');
  assert.equal(viewer.canNavCancel, false);
  assert.equal(active.canEditNav, false);
  assert.equal(active.editNavReason, '已有活动 Nav2 目标');
  const remote = deriveCapabilities({
    ...base, state: { ...base.state, authority_mode: 'REMOTE', active_controller_id: 'sid' },
  });
  assert.equal(remote.canEditNav, false);
  assert.match(remote.editNavReason, /仅在 AUTO/);
  assert.equal(remote.canNavCancel, false);
  assert.match(remote.navCancelReason, /仅在 AUTO/);
  const disconnected = deriveCapabilities({ ...base, controlReady: false });
  assert.equal(disconnected.canEditNav, false);
  assert.equal(disconnected.editNavReason, '控制通道未连接或未认证');
});

test('admin force release only applies to a live controller', () => {
  const remote = deriveCapabilities({
    ...base, role: 'admin',
    state: { ...base.state, authority_mode: 'REMOTE', active_controller_id: 'other' },
  });
  assert.equal(remote.canForceRelease, true);
  assert.equal(deriveCapabilities({ ...base, role: 'admin' }).canForceRelease, false);
  assert.equal(deriveCapabilities({ ...base, role: 'operator',
    state: { ...base.state, authority_mode: 'REMOTE', active_controller_id: 'other' },
  }).canForceRelease, false);
});

test('control state merge keeps fields absent from replies and telemetry accepts newer seq only', () => {
  const initial = { authority_mode: 'WAITING_FOR_NAV2_CANCEL', active_controller_id: 'sid', motion_armed: true };
  const merged = mergeControlState(initial, { type: 'takeover_result', authority_mode: 'REMOTE' });
  assert.equal(merged.authority_mode, 'REMOTE');
  assert.equal(merged.active_controller_id, 'sid');
  const first = { schema_version: 1, seq: 5, pose: {} };
  const accepted = applyTelemetryState(null, first);
  assert.equal(accepted.accepted, true);
  assert.equal(applyTelemetryState(first, { ...first, seq: 5 }).accepted, false);
  assert.equal(applyTelemetryState(first, { ...first, seq: 4 }).accepted, false);
  assert.equal(applyTelemetryState(first, { ...first, seq: 6 }).accepted, true);
  assert.equal(applyTelemetryState(first, { ...first, seq: 7, schema_version: 2 }).accepted, true);
  assert.equal(applyTelemetryState(first, { ...first, seq: 8, schema_version: 3 }).accepted, false);
  assert.equal(applyTelemetryState(first, null).accepted, false);
});

test('banners and labels make E-stop, SAFE_STOP and authority states visible', () => {
  assert.equal(describeEStopBanner({ state: { estop_latched: true } }).tone, 'estop');
  assert.equal(describeEStopBanner({ state: { motion_armed: false } }).tone, 'warn');
  assert.equal(describeEStopBanner({ state: { authority_mode: 'SAFE_STOP', motion_armed: true } }).tone, 'stop');
  assert.equal(describeEStopBanner({ state: { authority_mode: 'REMOTE', motion_armed: true, active_controller_id: 'sid' }, ownsControl: true }).tone, 'remote');
  assert.equal(describeEStopBanner({ state: { authority_mode: 'AUTO', motion_armed: true } }).tone, 'auto');
  assert.equal(authorityLabel('WAITING_FOR_NAV2_CANCEL'), '等待 Nav2 取消');
  assert.equal(describeReason('forbidden'), '当前角色无权限');
  assert.equal(isNavIdle(''), true);
  assert.equal(isNavIdle('idle'), true);
  assert.equal(isNavIdle('navigating'), false);
});

test('OSD lines expose video, link, latency and matched frame identity', () => {
  const lines = formatOsdLines({
    role: 'operator',
    state: { authority_mode: 'REMOTE' },
    mediaState: { width: 1536, height: 864, fps: 30, bitrate_bps: 4_000_000, quality_level: 0 },
    mediaStats: { video: { stages_ms: { encode: { p95_ms: 12.5 } } } },
    linkStats: { rttMs: 8, jitterMs: 3, packetLoss: 0.01, fps: 29.5 },
    clock: { valid: true, offset_ms: 1200, uncertainty_ms: 4 },
    e2eMs: 88.5,
    frameMeta: { frame_id: 42, capture_ts_mono_ns: 5_000_000_000 },
    avState: 'connected',
    dataState: 'connected',
  });
  assert.equal(lines.length, 5);
  assert.match(lines[0], /operator.*AV connected.*DATA connected.*REMOTE/);
  assert.match(lines[1], /fps 30\.0.*4\.00 Mbps.*L0 1536x864/);
  assert.match(lines[2], /rtt 8\.0 ms.*loss 1\.00%/);
  assert.match(lines[3], /e2e 88\.5 ms.*1200\.0±4\.0 ms.*enc p95 12\.5 ms/);
  assert.match(lines[4], /frame #42/);
  assert.equal(formatBitrate(1_500_000), '1.50 Mbps');
  assert.equal(formatOsdLines({})[4], 'frame #— (等待 rVFC/frame_meta)');
});
