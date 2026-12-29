// Pure console state derivation and formatting.  Keeping the role/authority
// rules here (instead of in DOM event handlers) makes them unit-testable and
// keeps the UI a projection of the same state the Data node reports.

import { normalizeRole, roleAllows } from './protocol.js';

export const AUTHORITY_LABELS = {
  AUTO: 'AUTO',
  WAITING_FOR_NAV2_CANCEL: '等待 Nav2 取消',
  REMOTE: 'REMOTE',
  SAFE_STOP: 'SAFE_STOP',
};

export function authorityLabel(mode) {
  return AUTHORITY_LABELS[mode] || mode || '未知';
}

export function describeReason(reason) {
  switch (reason) {
    case 'unauthorized': return '未认证或会话无效';
    case 'forbidden': return '当前角色无权限';
    case 'busy': return '忙（已有控制端或接管进行中）';
    case 'invalid_state': return '当前状态不允许';
    case 'timeout': return '请求超时';
    case 'stale': return '命令过期';
    case 'invalid_message': return '消息无效';
    case 'estop_latched': return 'E-stop 已锁存';
    case 'motion_disarmed': return '运动未重新武装';
    case 'waiting_nav2_cancel': return '等待 Nav2 取消目标';
    case 'waiting_odom': return '等待里程计';
    case 'waiting_still': return '等待机器人停稳';
    case 'not the active controller': return '不是当前活跃控制端';
    case '': return '';
    default: return reason || '未知原因';
  }
}

export function isNavIdle(navGoalState) {
  return !navGoalState || navGoalState === 'idle';
}

function deny(reason) {
  return { allowed: false, reason };
}

function allow() {
  return { allowed: true, reason: '' };
}

function checkGates(gates) {
  for (const gate of gates) {
    const result = gate();
    if (!result.allowed) return result;
  }
  return allow();
}

// Single source of truth for every gated control action.  Inputs mirror the
// browser state; the returned reasons are what the console shows next to a
// disabled button so a control is never silently inert.
export function deriveCapabilities({
  role = 'none',
  controlReady = false,
  motionReady = false,
  avControlReady = false,
  audioEnabled = true,
  state = {},
  controlToken = 0,
  sessionId = '',
  focused = true,
  visible = true,
  navGoalActive = null,
} = {}) {
  const normalizedRole = normalizeRole(role);
  // Derive role capability from the same matrix used for wire requests so the
  // UI and the Data node cannot drift apart.
  const canControl = roleAllows(normalizedRole, 'takeover_request');
  const canAdmin = roleAllows(normalizedRole, 'force_release_request');
  const mode = state.authority_mode || '';
  const estopLatched = Boolean(state.estop_latched);
  const motionArmed = Boolean(state.motion_armed);
  const activeController = state.active_controller_id || '';
  const ownsControl = Boolean(sessionId) && activeController === sessionId;
  const navGoalState = state.nav_goal_state || '';
  // The arbiter's nav_goal_state and telemetry-state.nav.state can observe the
  // same goal at slightly different times; either saying active blocks a new
  // dispatch and keeps cancellation available.
  const activeNavGoal = Boolean(navGoalActive) || !isNavIdle(navGoalState);

  const roleGate = () => canControl ? allow() : deny('当前角色只读');
  const dataGate = () => controlReady ? allow() : deny('控制通道未连接或未认证');
  const estopGate = () => estopLatched ? deny('E-stop 已锁存，需先解除') : allow();
  const armedGate = () => motionArmed ? allow() : deny('运动未重新武装');

  const takeover = (() => {
    const gate = checkGates([roleGate, dataGate, estopGate, armedGate]);
    if (!gate.allowed) return gate;
    if (mode === 'AUTO') return allow();
    if (mode === 'REMOTE' && ownsControl) return deny('已持有运动权');
    // RESIDUAL REMOTE after an E-stop release has no active controller; the
    // arbiter accepts a fresh takeover gate from this state.
    if (mode === 'REMOTE' && !activeController) return allow();
    if (mode === 'REMOTE') return deny('其他控制端持有运动权');
    if (mode === 'WAITING_FOR_NAV2_CANCEL') return deny('接管进行中');
    if (mode === 'SAFE_STOP') return deny('处于 SAFE_STOP，请先恢复');
    return deny('尚未收到控制状态');
  })();

  const release = (() => {
    const gate = checkGates([roleGate, dataGate, estopGate, armedGate]);
    if (!gate.allowed) return gate;
    if (mode !== 'REMOTE') return deny('当前不在 REMOTE');
    if (!ownsControl) return deny('本会话不是活跃控制端');
    return allow();
  })();

  const motion = (() => {
    const gate = checkGates([roleGate, dataGate, () => motionReady
      ? allow()
      : deny('运动通道未就绪'), estopGate, armedGate]);
    if (!gate.allowed) return gate;
    if (mode !== 'REMOTE') return deny('需先接管进入 REMOTE');
    if (!ownsControl) return deny('本会话不是活跃控制端');
    if (!controlToken) return deny('等待控制令牌');
    if (visible === false) return deny('页面不可见，已停止运动');
    if (focused === false) return deny('窗口失焦，已停止运动');
    return allow();
  })();

  const estop = checkGates([roleGate, dataGate]);

  const rearm = checkGates([roleGate, dataGate, estopGate]);

  const recover = (() => {
    const gate = checkGates([roleGate, dataGate, estopGate, armedGate]);
    if (!gate.allowed) return gate;
    if (mode !== 'SAFE_STOP') return deny('仅在 SAFE_STOP 可恢复');
    return allow();
  })();

  const forceRelease = (() => {
    if (!canAdmin) return deny('仅 admin 可强制释放');
    if (!controlReady) return deny('控制通道未连接或未认证');
    if (mode !== 'REMOTE' && mode !== 'WAITING_FOR_NAV2_CANCEL') {
      return deny('没有可强制释放的控制端');
    }
    return allow();
  })();

  const nav = (() => {
    const gate = checkGates([roleGate, dataGate, estopGate, armedGate]);
    if (!gate.allowed) return gate;
    if (mode !== 'AUTO') return deny('仅在 AUTO 且未接管时可下发目标点');
    if (activeNavGoal) return deny('已有活动 Nav2 目标');
    return allow();
  })();
  // Draft editing uses the same gate as dispatch: the ticket gates the whole
  // goal/cruise editing flow by role and AUTO/E-stop/armed/active-goal state.
  const editNav = nav;

  const navCancel = (() => {
    const gate = checkGates([roleGate, dataGate, estopGate, armedGate]);
    if (!gate.allowed) return gate;
    if (mode !== 'AUTO') return deny('仅在 AUTO 且未接管时可取消导航');
    if (!activeNavGoal) return deny('没有活动 Nav2 目标');
    return allow();
  })();

  const audioControl = (() => {
    const gate = roleGate();
    if (!gate.allowed) return gate;
    if (!avControlReady) return deny('AV 控制通道未连接');
    if (!audioEnabled) return deny('机器人音频未启用');
    return allow();
  })();

  const mediaAction = (() => {
    const gate = checkGates([roleGate, dataGate]);
    if (!gate.allowed) return gate;
    return allow();
  })();

  return {
    role: normalizedRole,
    canControl,
    canAdmin,
    ownsControl,
    mode,
    estopLatched,
    motionArmed,
    canTakeover: takeover.allowed,
    takeoverReason: takeover.reason,
    canRelease: release.allowed,
    releaseReason: release.reason,
    canSendMotion: motion.allowed,
    motionReason: motion.reason,
    canEstop: estop.allowed,
    estopReason: estop.reason,
    canRearm: rearm.allowed,
    rearmReason: rearm.reason,
    canRecover: recover.allowed,
    recoverReason: recover.reason,
    canForceRelease: forceRelease.allowed,
    forceReleaseReason: forceRelease.reason,
    canNavCommand: nav.allowed,
    navReason: nav.reason,
    canNavCancel: navCancel.allowed,
    navCancelReason: navCancel.reason,
    canEditNav: editNav.allowed,
    editNavReason: editNav.reason,
    canAudioControl: audioControl.allowed,
    audioReason: audioControl.reason,
    canMediaAction: mediaAction.allowed,
    mediaActionReason: mediaAction.reason,
  };
}

const CONTROL_STATE_FIELDS = [
  'authority_mode', 'active_controller_id', 'estop_latched', 'motion_armed',
  'nav_goal_state', 'lease_remaining_ms', 'lease_ms',
  'last_reject_reason', 'last_transition_reason',
];

// Merges only fields present on a reliable control message.  Replies to
// takeover/release carry `authority_mode` but not the full state, so the
// previous values are kept until the Data node's `state` broadcast lands.
export function mergeControlState(previous, message) {
  const next = { ...(previous || {}) };
  if (!message || typeof message !== 'object') return next;
  for (const key of CONTROL_STATE_FIELDS) {
    if (message[key] !== undefined) next[key] = message[key];
  }
  return next;
}

// Accepts a telemetry-state message only when its sequence is newer than the
// last rendered one (the channel is latest-only and ordered repair is not
// guaranteed across a reconnect).  Reconnect clears the caller's previous
// state so the first snapshot after auth is always accepted.
export function applyTelemetryState(previous, message) {
  if (!message || typeof message !== 'object') {
    return { accepted: false, reason: 'invalid', state: previous };
  }
  if (message.schema_version !== undefined &&
    Number(message.schema_version) !== 1 && Number(message.schema_version) !== 2) {
    return { accepted: false, reason: 'unsupported_schema', state: previous };
  }
  const seq = Number(message.seq);
  if (!Number.isFinite(seq)) {
    return { accepted: false, reason: 'invalid_seq', state: previous };
  }
  if (previous && Number.isFinite(Number(previous.seq)) &&
    seq <= Number(previous.seq)) {
    return { accepted: false, reason: 'stale', state: previous };
  }
  return { accepted: true, reason: '', state: message };
}

export function describeEStopBanner({
  state = {},
  ownsControl = false,
} = {}) {
  const mode = state.authority_mode || '';
  if (state.estop_latched) {
    return {
      tone: 'estop',
      text: 'E-STOP 已锁存 — 需本地/网关解除后重新武装',
    };
  }
  if (!state.motion_armed) {
    return { tone: 'warn', text: '运动未武装 — 需重新武装后才可接管或导航' };
  }
  if (mode === 'SAFE_STOP') {
    return { tone: 'stop', text: 'SAFE_STOP — 运动输出已停止，需显式恢复' };
  }
  if (mode === 'WAITING_FOR_NAV2_CANCEL') {
    return { tone: 'waiting', text: '接管中 — 等待 Nav2 取消目标并停稳' };
  }
  if (mode === 'REMOTE') {
    if (!state.active_controller_id) {
      return { tone: 'stop', text: 'REMOTE — 无活跃控制端，需重新接管或恢复' };
    }
    return {
      tone: 'remote',
      text: ownsControl ? 'REMOTE — 本会话持有运动权' : 'REMOTE — 其他控制端持有运动权',
    };
  }
  if (mode === 'AUTO') {
    return { tone: 'auto', text: 'AUTO — Nav2 拥有运动权' };
  }
  return { tone: 'idle', text: '控制状态未知' };
}

export function formatBitrate(bps) {
  const value = Number(bps);
  if (!Number.isFinite(value) || value <= 0) return '—';
  if (value >= 1e6) return `${(value / 1e6).toFixed(2)} Mbps`;
  return `${(value / 1e3).toFixed(0)} kbps`;
}

export function formatNumber(value, digits = 1) {
  const number = Number(value);
  if (!Number.isFinite(number)) return '—';
  return number.toFixed(digits);
}

// OSD lines drawn on the canvas over the video.  Tickets 17/18 extend the
// map/telemetry panels, but the OSD contract already includes the fields an
// operator needs while driving: link quality, weak-network level, latency and
// the matched frame identity.
export function formatOsdLines({
  role = 'none',
  state = {},
  mediaState = null,
  mediaStats = null,
  linkStats = null,
  clock = null,
  e2eMs = null,
  frameMeta = null,
  avState = 'unknown',
  dataState = 'unknown',
} = {}) {
  const lines = [];
  lines.push(`role ${role || 'none'} | AV ${avState} | DATA ${dataState} | ${authorityLabel(state.authority_mode)}`);
  const width = mediaState?.width || 0;
  const height = mediaState?.height || 0;
  const resolution = width && height ? `${width}x${height}` : '—';
  const fps = Number(mediaState?.fps ?? linkStats?.fps ?? 0);
  const bitrate = formatBitrate(mediaState?.bitrate_bps || linkStats?.bitrateBps);
  const level = Number(mediaState?.quality_level);
  const levelText = Number.isFinite(level) && level >= 0 ? `L${level}` : 'L—';
  lines.push(`fps ${formatNumber(fps, 1)} | ${bitrate} | ${levelText} ${resolution}`);
  const rtt = formatNumber(linkStats?.rttMs, 1);
  const jitter = formatNumber(linkStats?.jitterMs, 1);
  const loss = Number.isFinite(Number(linkStats?.packetLoss))
    ? (Number(linkStats.packetLoss) * 100).toFixed(2)
    : '—';
  lines.push(`rtt ${rtt} ms | jb ${jitter} ms | loss ${loss}%`);
  const pipeline = mediaStats?.video?.stages_ms;
  const p95 = pipeline?.encode?.p95_ms;
  const e2e = Number.isFinite(Number(e2eMs)) ? `${Number(e2eMs).toFixed(1)} ms` : '—';
  const offset = clock?.valid
    ? `${formatNumber(clock.offset_ms, 1)}±${formatNumber(clock.uncertainty_ms, 1)} ms`
    : '—';
  lines.push(`e2e ${e2e} | clock ${offset} | enc p95 ${p95 === undefined ? '—' : `${formatNumber(p95, 1)} ms`}`);
  if (frameMeta) {
    const captureMs = Number(frameMeta.capture_ts_mono_ns) / 1e6;
    lines.push(`frame #${frameMeta.frame_id ?? '—'} capture ${formatNumber(captureMs, 0)} ms`);
  } else {
    lines.push('frame #— (等待 rVFC/frame_meta)');
  }
  return lines;
}
