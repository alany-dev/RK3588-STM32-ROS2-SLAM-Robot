// Web console application for robot_webrtc (native ES modules, no build step).
// One authenticated signalling session opens both the AV and Data
// PeerConnections; media/telemetry panels read the robot's existing
// DataChannel contracts (tickets 11-15) without adding a second protocol.

import {
  buildControlEvent, encodeMotionFrame, normalizeRole, requestIdFor, roleAllows,
} from './protocol.js';
import {
  applyTelemetryState, authorityLabel, describeEStopBanner, describeReason,
  deriveCapabilities, formatBitrate, formatNumber, formatOsdLines,
  mergeControlState,
} from './console-model.js';
import { SignalingClient, defaultSignalingUrl } from './signaling.js';
import { AvLink } from './av-link.js';
import { DataLink } from './data-link.js';
import { DirectMotionInput } from './input.js';
import { FrameMetaRingBuffer } from './frame-meta-buffer.js';
import {
  ClockOffsetFilter, MAX_E2E_SAMPLES_PER_REPORT, audioCaptureMonoMsFromRtp, e2eMs,
  pruneE2eWindow, pushE2eWindowSample, takeE2eReportSamples,
  summarizeLatencySamples, videoCaptureMonoMsFromRtp,
} from './media-observation.js';
import { buildLatencyPanel } from './latency-panel.js';
import { MapSnapshotAssembler } from './map-snapshot.js';
import {
  buildMapScene, decodeCostmapRgba, drawMapScene,
} from './map-renderer.js';
import {
  acceptPerceptionMessage, decodeObjectMask, depthToRgba, evaluatePerception,
  isPerceptionMode, maskImageRect, parsePerceptionMessage,
} from './perception.js';
import {
  degradationEntries, describeDegraded, mapMetaText, mediaLatencyText, mediaStateText,
  perceptionObjectLines, perceptionStatusText, telemetryPanels,
  withSampledHealth,
} from './telemetry-view.js';
import {
  addNavDraftPoint, clearNavDraft, describeNavDraft, describeNavFailure,
  describeNavPoint, describeNavReason, describeNavResult, hasActiveNavGoal,
  makeNavResult, mapClickToNavPoint, moveNavDraftPoint, NAV_MAX_WAYPOINTS,
  navDraftActionGating, removeNavDraftPoint,
} from './nav-goals.js';

const ROLE_LABELS = {
  viewer: 'viewer 只读',
  operator: 'operator 操作员',
  admin: 'admin 管理员',
  none: '未连接',
};

function makeControlError(code, message) {
  const error = new Error(message || code);
  error.code = code;
  return error;
}

function safeError(error) {
  if (!error) return 'unknown';
  return error.message ? error.message : String(error);
}

function round(value, digits = 1) {
  const number = Number(value);
  if (!Number.isFinite(number)) return 0;
  const factor = 10 ** digits;
  return Math.round(number * factor) / factor;
}

function clamp(value, minimum, maximum) {
  const number = Number(value);
  if (!Number.isFinite(number)) return minimum;
  return Math.max(minimum, Math.min(maximum, number));
}

const state = {
  role: 'none',
  sessionId: '',
  robotId: '',
  token: '',
  tokenExpiresAt: 0,
  ready: false,
  iceServers: [],
  endpoints: { av: false, data: false },
  signalingState: 'disconnected',
  reconnectAttempts: 0,
  fatalReason: '',
  loggingOut: false,
  av: {
    pcState: 'new',
    controlOpen: false,
    videoTrack: false,
    audioTrack: false,
    mediaState: null,
    mediaStats: null,
    mediaQuality: null,
    audio: null,
    clock: { valid: false, offset_ms: 0, uncertainty_ms: 0, samples: 0, min_rtt_ms: 0 },
    clockFilter: new ClockOffsetFilter({ maxSamples: 10 }),
    frameBuffer: new FrameMetaRingBuffer({ windowMs: 1500, maxRecords: 256 }),
    lastFrameMeta: null,
    matchedFrame: null,
    lastRtpTimestamp: null,
    e2eMs: null,
    e2ePending: [],
    e2eWindow: [],
    e2eStats: null,
    linkStats: {
      rttMs: 0, jitterMs: 0, packetLoss: 0, fps: 0, bitrateBps: 0,
      framesDecoded: 0, framesDropped: 0, bytesReceived: 0,
      audioPacketsReceived: 0, videoPacketsReceived: 0,
    },
    frameTimes: [],
    reportCount: 0,
    lastReportAt: 0,
    lastBytes: null,
    lastFramesDecoded: null,
    audioPlayBlocked: false,
    perceptionChannelOpen: false,
  },
  maps: {
    assembler: new MapSnapshotAssembler(),
    global: null,
    local: null,
    globalImage: null,
    localImage: null,
    decodeTokens: { global: 0, local: 0 },
    decodeErrors: 0,
    rejected: 0,
    stale: 0,
    lastReject: '',
    lastRejectAtMb: 0,
  },
  perception: {
    channelOpen: false,
    message: null,
    overlay: null,
    parseErrors: 0,
    rejected: 0,
    acceptedCount: 0,
    lastError: '',
    mode: 'matched',
  },
  data: {
    pcState: 'new',
    channels: {
      control: 'connecting',
      motion: 'connecting',
      'telemetry-state': 'connecting',
      'telemetry-map': 'connecting',
    },
    authenticated: false,
    authReason: '',
    authInFlight: false,
    authDirty: false,
  },
  control: {
    authority_mode: '',
    active_controller_id: '',
    estop_latched: false,
    motion_armed: false,
    nav_goal_state: '',
    lease_remaining_ms: 0,
    lease_ms: 0,
    last_reject_reason: '',
    last_transition_reason: '',
  },
  controlToken: 0,
  nav: {
    draft: [],
    busy: '',
    lastResult: null,
  },
  telemetry: null,
  lastHealth: null,
  focused: true,
  visible: true,
  manualStop: false,
  deadmanTripped: false,
  pttActive: false,
  fullDuplex: false,
  micMuted: false,
  speakerMuted: false,
  robotVolume: 0.8,
  busyAction: '',
  logs: [],
  pending: new Map(),
  requestCounter: 0,
  caps: null,
};

let signaling = null;
let avLink = null;
let dataLink = null;
let input = null;
let motionTimer = null;
let avPingTimer = null;
let avReportTimer = null;
let osdTimer = null;
let videoGeneration = 0;
let adminPollTimer = null;
let signalingReconnectTimer = null;
let renderScheduled = false;
let motionSeq = 0;
let framesSent = 0;
let framesSentRemote = 0;
let micStream = null;
let micTrack = null;
let loginAutoStarted = false;
let mediaActionStatus = '';

const el = {};

const IDS = [
  'login', 'login-form', 'pairing-code', 'login-submit', 'login-status', 'web-health',
  'console', 'robot-id', 'role-badge', 'signaling-badge', 'av-badge', 'data-badge',
  'estop-banner', 'degraded-banner', 'remote-video', 'video-osd', 'remote-audio', 'video-placeholder',
  'audio-unlock-btn', 'keyframe-btn', 'local-mute-btn', 'local-volume', 'link-stats',
  'status-authority', 'status-role', 'status-estop', 'status-armed', 'status-lease',
  'status-signaling', 'status-endpoints', 'status-channels', 'status-nav',
  'status-pose', 'status-speed', 'status-battery', 'status-latency', 'status-health',
  'status-reject', 'status-transition', 'status-degraded', 'status-services',
  'status-network', 'status-audio', 'status-telemetry',
  'degradation-list', 'degrade-hold-btn', 'degrade-retry-btn', 'degrade-auto-btn',
  'degradation-reason',
  'motion-reason', 'takeover-btn', 'release-btn', 'recover-auto-btn',
  'recover-remote-btn', 'rearm-btn', 'force-release-btn', 'estop-btn', 'stop-btn',
  'joystick-base', 'joystick-handle', 'motion-values', 'viewer-readonly-note',
  'ptt-btn', 'full-duplex', 'mic-mute-btn', 'speaker-mute-btn', 'robot-volume',
  'robot-volume-value', 'audio-reason', 'audio-state', 'audio-uplink',
  'nav-reason', 'nav-state', 'nav-goal', 'nav-route', 'nav-current-waypoint',
  'nav-failure', 'nav-result', 'nav-draft-summary', 'nav-draft-list',
  'nav-edit-reason', 'nav-send-goal-btn', 'nav-send-cruise-btn', 'nav-cancel-btn',
  'nav-clear-draft-btn', 'nav-cancel-reason',
  'admin-panel', 'admin-status', 'admin-sessions', 'admin-codes',
  'create-operator-code', 'create-viewer-code', 'admin-refresh',
  'media-state', 'media-stats', 'clock-info', 'e2e-info', 'log-list',
  'latency-e2e', 'latency-e2e-detail', 'latency-video-stages',
  'latency-ai-stages', 'latency-audio', 'latency-control', 'latency-frames',
  'global-map', 'local-map', 'global-map-meta', 'local-map-meta',
  'overlay-mode', 'perception-status', 'perception-summary', 'perception-list',
];

function cacheDom() {
  for (const id of IDS) el[id] = document.getElementById(id);
}

function setText(id, text) {
  const node = el[id];
  if (node && node.textContent !== text) node.textContent = text;
}

function setDisabled(id, disabled, reason = '') {
  const node = el[id];
  if (!node) return;
  node.disabled = Boolean(disabled);
  if (reason) node.title = reason;
  else node.removeAttribute('title');
}

function appendLog(text) {
  const stamp = new Date().toLocaleTimeString('zh-CN', { hour12: false });
  const line = `[${stamp}] ${text}`;
  state.logs.push(line);
  while (state.logs.length > 120) state.logs.shift();
  renderLogs();
}

function renderLogs() {
  const node = el['log-list'];
  if (!node) return;
  const lines = state.logs.slice(-40).join('\n');
  if (node.textContent !== lines) {
    node.textContent = lines;
    node.scrollTop = node.scrollHeight;
  }
}

function scheduleRender() {
  if (renderScheduled) return;
  renderScheduled = true;
  if (typeof requestAnimationFrame === 'function') {
    requestAnimationFrame(() => { renderScheduled = false; render(); });
  } else {
    setTimeout(() => { renderScheduled = false; render(); }, 16);
  }
}

function showLogin(message = '') {
  resetLoginAuto();
  if (el.login) el.login.hidden = false;
  if (el.console) el.console.hidden = true;
  setText('login-status', message);
  if (el['login-submit']) el['login-submit'].disabled = false;
}

function showConsole() {
  if (el.login) el.login.hidden = true;
  if (el.console) el.console.hidden = false;
}

function resetLoginAuto() {
  loginAutoStarted = false;
}

function resetSessionState() {
  state.role = 'none';
  state.sessionId = '';
  state.token = '';
  state.tokenExpiresAt = 0;
  state.ready = false;
  state.fatalReason = '';
  state.iceServers = [];
  state.endpoints = { av: false, data: false };
  state.reconnectAttempts = 0;
  state.control = {
    authority_mode: '', active_controller_id: '', estop_latched: false,
    motion_armed: false, nav_goal_state: '', lease_remaining_ms: 0,
    lease_ms: 0, last_reject_reason: '', last_transition_reason: '',
  };
  state.controlToken = 0;
  state.telemetry = null;
  state.lastHealth = null;
  state.manualStop = false;
  state.deadmanTripped = false;
  state.busyAction = '';
  state.pttActive = false;
  state.fullDuplex = false;
  state.micMuted = false;
  state.speakerMuted = false;
  state.data.pcState = 'new';
  state.data.channels = {
    control: 'connecting', motion: 'connecting',
    'telemetry-state': 'connecting', 'telemetry-map': 'connecting',
  };
  state.data.authenticated = false;
  state.data.authReason = '';
  state.data.authInFlight = false;
  state.data.authDirty = false;
  state.av.pcState = 'new';
  state.av.controlOpen = false;
  state.av.videoTrack = false;
  state.av.audioTrack = false;
  state.av.mediaState = null;
  state.av.mediaStats = null;
  state.av.mediaQuality = null;
  state.av.audio = null;
  state.av.clock = { valid: false, offset_ms: 0, uncertainty_ms: 0, samples: 0, min_rtt_ms: 0 };
  state.av.clockFilter.reset();
  state.av.frameBuffer.clear();
  state.av.lastFrameMeta = null;
  state.av.matchedFrame = null;
  state.av.lastRtpTimestamp = null;
  state.av.e2eMs = null;
  state.av.e2ePending = [];
  state.av.e2eWindow = [];
  state.av.e2eStats = null;
  state.av.linkStats = {
    rttMs: 0, jitterMs: 0, packetLoss: 0, fps: 0, bitrateBps: 0,
    framesDecoded: 0, framesDropped: 0, bytesReceived: 0,
    audioPacketsReceived: 0, videoPacketsReceived: 0,
  };
  state.av.frameTimes = [];
  state.av.reportCount = 0;
  state.av.lastReportAt = 0;
  state.av.lastBytes = null;
  state.av.lastFramesDecoded = null;
  state.av.audioPlayBlocked = false;
  state.av.perceptionChannelOpen = false;
  resetMapState();
  resetPerceptionState();
  resetNavState();
  state.pending.clear();
  state.logs = [];
  renderLogs();
}

function resetMapState() {
  state.maps.assembler.reset();
  state.maps.global = null;
  state.maps.local = null;
  state.maps.globalImage = null;
  state.maps.localImage = null;
  state.maps.decodeTokens.global += 1;
  state.maps.decodeTokens.local += 1;
  state.maps.decodeErrors = 0;
  state.maps.rejected = 0;
  state.maps.stale = 0;
  state.maps.lastReject = '';
  state.maps.lastRejectAtMb = 0;
}

function resetNavState() {
  state.nav.draft = [];
  state.nav.busy = '';
  state.nav.lastResult = null;
}

function resetPerceptionState() {
  state.perception.message = null;
  state.perception.overlay = null;
  state.perception.parseErrors = 0;
  state.perception.rejected = 0;
  state.perception.acceptedCount = 0;
  state.perception.lastError = '';
}

function teardownLinks() {
  stopMotionLoop();
  stopAvReporting();
  stopAdminPolling();
  if (signalingReconnectTimer !== null) {
    clearTimeout(signalingReconnectTimer);
    signalingReconnectTimer = null;
  }
  for (const [id, entry] of state.pending) {
    clearTimeout(entry.timer);
    state.pending.delete(id);
    entry.reject(makeControlError('closed', '连接已关闭'));
  }
  if (avLink) {
    const link = avLink;
    avLink = null;
    link.close();
  }
  if (dataLink) {
    const link = dataLink;
    dataLink = null;
    link.close();
  }
  stopPtt();
  releaseMic();
  videoGeneration += 1;
  if (el['remote-video']) el['remote-video'].srcObject = null;
  if (el['remote-audio']) el['remote-audio'].srcObject = null;
  if (el['video-osd']) {
    const context = el['video-osd'].getContext('2d');
    if (context) context.clearRect(0, 0, el['video-osd'].width, el['video-osd'].height);
  }
}

// --------------------------------------------------------------------------
// Signalling and session lifecycle
// --------------------------------------------------------------------------

function connectWithPairingCode(code) {
  const trimmed = String(code || '').trim();
  if (!trimmed) {
    setText('login-status', '请输入一次性配对码');
    return;
  }
  teardownLinks();
  resetSessionState();
  state.loggingOut = false;
  showLogin('正在连接信令服务…');
  if (el['login-submit']) el['login-submit'].disabled = true;
  signaling.connect({ pairingCode: trimmed });
}

function logout(message = '') {
  state.loggingOut = true;
  if (signalingReconnectTimer !== null) {
    clearTimeout(signalingReconnectTimer);
    signalingReconnectTimer = null;
  }
  signaling?.disconnect();
  teardownLinks();
  resetSessionState();
  state.signalingState = 'disconnected';
  showLogin(message);
  render();
}

function handleSignalingState(status) {
  state.signalingState = status;
  scheduleRender();
}

function handleSignalingError(message) {
  const code = message?.error || 'error';
  const detail = message?.message ? ` (${message.message})` : '';
  if (code === 'endpoint_offline' || code === 'not_found') {
    appendLog(`信令: ${code}${detail}`);
    return;
  }
  const fatal = !state.ready || code === 'session_expired' ||
    code === 'unauthorized' || code === 'busy' ||
    (code === 'forbidden' && /kick/i.test(message?.message || ''));
  if (fatal) state.fatalReason = `${describeReason(code)}${detail}`;
  appendLog(`信令错误: ${code}${detail}`);
  if (fatal) {
    const reason = state.fatalReason;
    // The server closes fatal auth/revocation errors itself; if it only
    // reports the error, close here so the login screen is reached.
    if (signaling?.isOpen) signaling.disconnect();
    teardownLinks();
    resetSessionState();
    showLogin(reason);
  }
  scheduleRender();
}

function handleSignalingClose() {
  state.signalingState = 'closed';
  stopAvReporting();
  if (state.loggingOut) return;
  if (state.fatalReason) {
    const reason = state.fatalReason;
    teardownLinks();
    resetSessionState();
    showLogin(reason);
    render();
    return;
  }
  if (!state.token) {
    teardownLinks();
    showLogin('信令连接已断开，请重新配对');
    render();
    return;
  }
  triggerSafetyStop('signaling_lost');
  if (state.reconnectAttempts >= 6) {
    teardownLinks();
    resetSessionState();
    showLogin('信令连接失败，请重新配对');
    render();
    return;
  }
  const delay = Math.min(5000, 1000 * (state.reconnectAttempts + 1));
  state.reconnectAttempts += 1;
  appendLog(`信令断开，${Math.round(delay / 1000)}s 后重连（第 ${state.reconnectAttempts} 次）`);
  if (signalingReconnectTimer !== null) clearTimeout(signalingReconnectTimer);
  signalingReconnectTimer = setTimeout(() => {
    signalingReconnectTimer = null;
    if (state.loggingOut || !state.token) return;
    signaling.connect({ sessionToken: state.token });
  }, delay);
  scheduleRender();
}

function handleReady(message) {
  const previousRole = state.role;
  state.ready = true;
  state.fatalReason = '';
  state.sessionId = String(message.session_id || state.sessionId);
  state.robotId = String(message.robot_id || state.robotId || '');
  state.role = normalizeRole(message.role);
  state.token = typeof message.token === 'string' ? message.token : state.token;
  state.tokenExpiresAt = Number(message.token_expires_at) || 0;
  state.iceServers = Array.isArray(message.ice_servers)
    ? message.ice_servers
    : state.iceServers;
  state.reconnectAttempts = 0;
  updateEndpoints(Array.isArray(message.endpoints) ? message.endpoints : [], false);
  showConsole();
  if (previousRole !== 'none' && previousRole !== state.role) {
    appendLog(`角色变更: ${ROLE_LABELS[previousRole] || previousRole} -> ${ROLE_LABELS[state.role] || state.role}`);
    state.busyAction = '';
    if (!roleAllows(state.role, 'takeover_request')) {
      // Losing the control role takes the control UI and any in-flight
      // request away immediately; the new session token is sent to the Data
      // node below so it repeats the role check on its side.
      state.controlToken = 0;
      rejectPending('forbidden');
      resetNavState();
      triggerSafetyStop('role_changed');
      stopPtt();
      releaseMic();
    }
  }
  render();
  sendAuth();
  startLinksForEndpoints();
  ensureAdminPolling();
}

function updateEndpoints(statuses, startLinks = true) {
  const previous = { ...state.endpoints };
  for (const entry of statuses) {
    if (!entry || (entry.endpoint !== 'av' && entry.endpoint !== 'data')) continue;
    state.endpoints[entry.endpoint] = Boolean(entry.online);
  }
  if (startLinks) startLinksForEndpoints(previous);
}

function handleEndpointStatus(statuses) {
  updateEndpoints(statuses, true);
  scheduleRender();
}

function startLinksForEndpoints(previous = null) {
  if (!state.ready) return;
  if (state.endpoints.av) {
    if (!avLink) createAvLink();
    if (avLink && !avLink.started) {
      avLink.start(state.iceServers).catch((error) => appendLog(`AV 启动失败: ${safeError(error)}`));
    } else if (avLink && previous && previous.av === false &&
      avLink.connectionState !== 'connected') {
      avLink.rebuild('endpoint_online');
    }
  }
  if (state.endpoints.data) {
    if (!dataLink) createDataLink();
    if (dataLink && !dataLink.started) {
      dataLink.start(state.iceServers).catch((error) => appendLog(`Data 启动失败: ${safeError(error)}`));
    } else if (dataLink && previous && previous.data === false &&
      dataLink.connectionState !== 'connected') {
      dataLink.rebuild('endpoint_online');
    }
  }
}

function handleRelay(message) {
  if (!message || typeof message !== 'object') return;
  if (message.endpoint === 'av' && avLink) {
    avLink.handleSignal(message);
  } else if (message.endpoint === 'data' && dataLink) {
    dataLink.handleSignal(message);
  }
}

// --------------------------------------------------------------------------
// AV link, video/OSD, audio and media stats
// --------------------------------------------------------------------------

function createAvLink() {
  avLink = new AvLink({
    sendOffer: (endpoint, sdp, options) => signaling.sendOffer(endpoint, sdp, options),
    sendCandidate: (endpoint, candidate, mid) => signaling.sendCandidate(endpoint, candidate, mid),
    onStateChange: (pcState) => {
      state.av.pcState = pcState;
      // `controlOpen` follows the av-control DataChannel itself.  A brief
      // ICE/connection-state flap (or a background tab) must not clear it
      // while the channel is still open; onControlClose owns that transition.
      if (pcState === 'closed') {
        state.av.controlOpen = false;
        stopAvReporting();
      }
      scheduleRender();
    },
    onError: (kind, error) => appendLog(`AV ${kind}: ${safeError(error)}`),
    onBye: (message) => appendLog(`AV 会话结束: ${message.reason || 'bye'}`),
    onRebuild: () => resetAvConnectionState(),
    onNotice: (text) => appendLog(text),
    onTrack: (track) => attachAvTrack(track),
    onControlOpen: () => {
      state.av.controlOpen = true;
      appendLog('av-control 已打开');
      startAvReporting();
      avLink?.sendControl({ type: 'keyframe_request' });
      scheduleRender();
    },
    onControlClose: () => {
      state.av.controlOpen = false;
      stopAvReporting();
      appendLog('av-control 已关闭');
      scheduleRender();
    },
    onControlMessage: (message) => handleAvControlMessage(message),
    onPerceptionOpen: () => {
      state.perception.channelOpen = true;
      state.av.perceptionChannelOpen = true;
      appendLog('av-perception 通道已打开');
      scheduleRender();
    },
    onPerceptionClose: () => {
      state.perception.channelOpen = false;
      state.av.perceptionChannelOpen = false;
      appendLog('av-perception 通道已关闭');
      scheduleRender();
    },
    onPerceptionMessage: (data) => handlePerceptionMessage(data),
  });
}

function resetAvConnectionState() {
  stopAvReporting();
  videoGeneration += 1;
  state.av.controlOpen = false;
  state.av.perceptionChannelOpen = false;
  state.perception.channelOpen = false;
  resetPerceptionState();
  state.av.videoTrack = false;
  state.av.audioTrack = false;
  state.av.e2eMs = null;
  state.av.matchedFrame = null;
  state.av.lastRtpTimestamp = null;
  state.av.e2ePending = [];
  state.av.e2eWindow = [];
  state.av.e2eStats = null;
  state.av.lastFrameMeta = null;
  state.av.frameBuffer.clear();
  state.av.clockFilter.reset();
  state.av.clock = { valid: false, offset_ms: 0, uncertainty_ms: 0, samples: 0, min_rtt_ms: 0 };
  state.av.frameTimes = [];
  state.av.reportCount = 0;
  state.av.lastReportAt = 0;
  state.av.lastBytes = null;
  state.av.lastFramesDecoded = null;
  state.av.linkStats = {
    rttMs: 0, jitterMs: 0, packetLoss: 0, fps: 0, bitrateBps: 0,
    framesDecoded: 0, framesDropped: 0, bytesReceived: 0,
    audioPacketsReceived: 0, videoPacketsReceived: 0,
  };
  if (el['remote-video']) el['remote-video'].srcObject = null;
  if (el['remote-audio']) el['remote-audio'].srcObject = null;
  appendLog('AV 连接重建中…');
  scheduleRender();
}

function attachAvTrack(track) {
  if (track.kind === 'video') {
    state.av.videoTrack = true;
    const video = el['remote-video'];
    if (video) {
      video.srcObject = new MediaStream([track]);
      video.muted = true;
      video.play().catch((error) => appendLog(`视频自动播放被阻止: ${safeError(error)}`));
      videoGeneration += 1;
      registerVideoFrame(video, videoGeneration);
    }
    state.av.audioPlayBlocked = false;
  } else if (track.kind === 'audio') {
    state.av.audioTrack = true;
    const audio = el['remote-audio'];
    if (audio) {
      audio.srcObject = new MediaStream([track]);
      audio.play().catch(() => {
        state.av.audioPlayBlocked = true;
        scheduleRender();
      });
    }
  }
  track.addEventListener('ended', () => {
    if (track.kind === 'video') state.av.videoTrack = false;
    if (track.kind === 'audio') state.av.audioTrack = false;
    scheduleRender();
  });
  scheduleRender();
}

function registerVideoFrame(video, generation) {
  if (!video || typeof video.requestVideoFrameCallback !== 'function') return;
  const callback = (now, metadata) => {
    if (generation !== videoGeneration) return;
    const times = state.av.frameTimes;
    times.push(now);
    while (times.length > 0 && now - times[0] > 1000) times.shift();
    if (metadata && metadata.rtpTimestamp !== undefined) {
      const rtpTimestamp = Number(metadata.rtpTimestamp) >>> 0;
      state.av.lastRtpTimestamp = rtpTimestamp;
      let frameMeta = state.av.frameBuffer.findByRtpTimestamp(metadata.rtpTimestamp, 10);
      let nearestFrame = false;
      let frameMetaUncertaintyMs = 0;
      if (!frameMeta) {
        // No exact frame_meta: fall back to the nearest buffered frame and carry
        // the RTP distance as a timestamp uncertainty for 3D live projection.
        const nearest = state.av.frameBuffer.nearestByRtpTimestamp(metadata.rtpTimestamp);
        if (nearest && nearest.deltaTicks <= 90000 * 0.5) {
          frameMeta = nearest.meta;
          nearestFrame = true;
          frameMetaUncertaintyMs = nearest.deltaTicks / 90;
        }
      }
      if (frameMeta) {
        state.av.matchedFrame = {
          meta: frameMeta,
          rtpTimestamp,
          expectedDisplayTime: Number(metadata.expectedDisplayTime),
          presentationTime: Number(metadata.presentationTime),
          receivedAt: now,
          nearestFrame,
          frameMetaUncertaintyMs,
        };
      } else {
        // Keep display frame metadata and its rtpTimestamp from the same
        // rVFC callback; stale frame metadata must not be paired with a newer
        // RTP timestamp for Δ_align.
        state.av.matchedFrame = null;
      }
      if (state.av.clock.valid) {
        // Capture time comes from the exact frame_meta match when available,
        // otherwise directly from rVFC's RTP timestamp (90 kHz SOF-derived).
        const captureMs = frameMeta && !nearestFrame
          ? Number(frameMeta.capture_ts_mono_ns) / 1e6
          : videoCaptureMonoMsFromRtp(
            rtpTimestamp, now + state.av.clock.offset_ms);
        const expectedRobot = Number(metadata.expectedDisplayTime) +
          state.av.clock.offset_ms;
        if (Number.isFinite(captureMs) && Number.isFinite(expectedRobot)) {
          const e2e = expectedRobot - captureMs;
          state.av.e2eMs = e2e;
          if (e2e > 0 && e2e < 5000) {
            state.av.e2ePending.push(e2e);
            while (state.av.e2ePending.length > MAX_E2E_SAMPLES_PER_REPORT) {
              state.av.e2ePending.shift();
            }
            pushE2eWindowSample(state.av.e2eWindow, now, e2e);
          }
        }
      }
    }
    if (video.requestVideoFrameCallback) {
      video.requestVideoFrameCallback(callback);
    }
  };
  video.requestVideoFrameCallback(callback);
}

function stopAvReporting() {
  if (avPingTimer !== null) {
    clearInterval(avPingTimer);
    avPingTimer = null;
  }
  if (avReportTimer !== null) {
    clearInterval(avReportTimer);
    avReportTimer = null;
  }
}

function startAvReporting() {
  stopAvReporting();
  avPingTimer = setInterval(() => {
    if (!state.av.controlOpen || !avLink?.controlOpen) return;
    avLink.sendControl({ type: 'ping', t0: performance.now() });
  }, 1000);
  avReportTimer = setInterval(() => {
    sendE2eReport().catch((error) => appendLog(`e2e 报告失败: ${safeError(error)}`));
  }, 1000);
}

function handleAvControlMessage(message) {
  if (!message || typeof message !== 'object') return;
  switch (message.type) {
    case 'pong': {
      const t3 = performance.now();
      const sample = state.av.clockFilter.add(
        Number(message.t0), Number(message.t1), t3);
      if (sample) {
        const filter = state.av.clockFilter;
        state.av.clock = {
          valid: true,
          offset_ms: filter.offsetMs(),
          uncertainty_ms: filter.uncertaintyMs(),
          samples: filter.samples.length,
          min_rtt_ms: filter.minRttMs(),
        };
        scheduleRender();
      }
      break;
    }
    case 'media_state':
      state.av.mediaState = message;
      if (message.audio) applyAudioState(message.audio);
      scheduleRender();
      break;
    case 'media_stats':
      state.av.mediaStats = message;
      scheduleRender();
      break;
    case 'frame_meta':
      state.av.lastFrameMeta = message;
      state.av.frameBuffer.push(message);
      break;
    case 'quality_level':
      state.av.mediaQuality = message;
      appendLog(`弱网档位 -> L${message.level} ${message.width}x${message.height}@${message.fps} ${formatBitrate(message.bitrate_bps)}${message.reason ? ` (${message.reason})` : ''}`);
      scheduleRender();
      break;
    case 'audio_control_ack':
      if (message.audio) applyAudioState(message.audio);
      if (!message.ok) appendLog(`音频控制被拒绝: ${message.error || 'unknown'}`);
      scheduleRender();
      break;
    case 'keyframe_ack':
      if (!message.ok) appendLog(`关键帧请求被拒绝: ${message.reason || 'unknown'}`);
      break;
    case 'media_config_ack':
      if (!message.ok) appendLog(`媒体配置被拒绝: ${message.error || 'unknown'}`);
      break;
    case 'control_error':
      appendLog(`AV 控制错误: ${message.error || 'unknown'}${message.message ? ` (${message.message})` : ''}`);
      break;
    default:
      break;
  }
}

function applyAudioState(audio) {
  if (!audio || typeof audio !== 'object') return;
  state.av.audio = audio;
  state.fullDuplex = audio.ptt_mode === false;
  state.micMuted = Boolean(audio.mic_muted);
  state.speakerMuted = Boolean(audio.speaker_muted);
  if (Number.isFinite(Number(audio.volume))) {
    state.robotVolume = clamp(Number(audio.volume), 0, 1);
  }
  syncMicrophoneEnabled();
}

async function sendE2eReport() {
  const link = avLink;
  if (!link || !link.pc || !state.av.controlOpen) return;
  let report;
  try {
    report = await link.pc.getStats();
  } catch (error) {
    return;
  }
  if (link !== avLink || !state.av.controlOpen) return;
  let video = null;
  let audio = null;
  let pair = null;
  report.forEach((entry) => {
    if (entry.type === 'inbound-rtp' && entry.kind === 'video') video = entry;
    else if (entry.type === 'inbound-rtp' && entry.kind === 'audio') audio = entry;
    else if (entry.type === 'candidate-pair' &&
      (entry.selected || entry.nominated) && entry.state === 'succeeded') {
      pair = entry;
    }
  });
  const now = performance.now();
  const dt = state.av.lastReportAt > 0
    ? Math.max(0.001, (now - state.av.lastReportAt) / 1000)
    : 1;
  state.av.lastReportAt = now;
  const framesDecoded = Number(video?.framesDecoded || 0);
  const framesDropped = Number(video?.framesDropped || 0);
  const videoReceived = Number(video?.packetsReceived || 0);
  const videoLost = Number(video?.packetsLost || 0);
  const audioReceived = Number(audio?.packetsReceived || 0);
  const audioLost = Number(audio?.packetsLost || 0);
  const bytes = Number(video?.bytesReceived || 0);
  const bitrateBps = state.av.lastBytes !== null
    ? Math.max(0, (bytes - state.av.lastBytes) * 8 / dt)
    : 0;
  state.av.lastBytes = bytes;
  const fps = Number(video?.framesPerSecond) ||
    (state.av.lastFramesDecoded !== null
      ? Math.max(0, (framesDecoded - state.av.lastFramesDecoded) / dt)
      : 0);
  state.av.lastFramesDecoded = framesDecoded;
  const jitterBufferMs = video?.jitterBufferDelay && video?.jitterBufferEmittedCount
    ? (video.jitterBufferDelay / video.jitterBufferEmittedCount) * 1000
    : 0;
  const decodeMs = framesDecoded > 0 && video?.totalDecodeTime
    ? (video.totalDecodeTime / framesDecoded) * 1000
    : 0;
  const jitterMs = Number(video?.jitter || 0) * 1000;
  const totalLost = videoLost + audioLost;
  const totalReceived = videoReceived + audioReceived;
  const packetLoss = totalLost + totalReceived > 0
    ? totalLost / (totalLost + totalReceived)
    : 0;
  const rttMs = pair?.currentRoundTripTime
    ? pair.currentRoundTripTime * 1000
    : 0;
  state.av.linkStats = {
    rttMs, jitterMs, packetLoss, fps, bitrateBps,
    framesDecoded, framesDropped, bytesReceived: bytes,
    audioPacketsReceived: audioReceived, videoPacketsReceived: videoReceived,
  };
  const reportCount = ++state.av.reportCount;
  const pendingE2e = takeE2eReportSamples(state.av.e2ePending);
  pruneE2eWindow(state.av.e2eWindow, now);
  state.av.e2eStats = summarizeLatencySamples(
    state.av.e2eWindow.map((entry) => entry.ms));
  const payload = {
    type: 'e2e_report',
    timestamp: new Date().toISOString(),
    jitterBuffer: round(jitterBufferMs, 3),
    decode: round(decodeMs, 3),
    videoBuffer: 0,
    totalPlayback: round(jitterBufferMs + decodeMs, 3),
    rtt: round(rttMs, 3),
    packetLoss: Number(packetLoss.toFixed(4)),
    fps: round(fps, 3),
    framesDecoded,
    framesDropped,
    reportCount,
  };
  if (pendingE2e.length > 0) {
    payload.e2eMs = round(pendingE2e[pendingE2e.length - 1], 3);
    payload.e2eSamples = pendingE2e.map((value) => round(value, 3));
  }
  if (state.av.clock.valid) {
    payload.clockOffset = state.av.clock.offset_ms;
    payload.clockOffsetUncertainty = state.av.clock.uncertainty_ms;
    payload.clockOffsetSamples = state.av.clock.samples;
  }
  const audioReport = buildAudioE2e(audio, jitterBufferMs);
  if (audioReport) payload.audio = audioReport;
  link.sendControl(payload);
  scheduleRender();
}

function buildAudioE2e(audio, audioJitterMs) {
  if (!audio || !state.av.clock.valid || !avLink?.audioTransceiver) return null;
  let sources = [];
  try {
    const receiver = avLink.audioTransceiver.receiver;
    if (receiver && typeof receiver.getSynchronizationSources === 'function') {
      sources = receiver.getSynchronizationSources() || [];
    }
  } catch (error) {
    return null;
  }
  if (sources.length === 0) return null;
  const source = sources[sources.length - 1];
  const nowRobotMonoMs = performance.now() + state.av.clock.offset_ms;
  const captureMonoMs = audioCaptureMonoMsFromRtp(
    source.rtpTimestamp, nowRobotMonoMs);
  if (!Number.isFinite(captureMonoMs)) return null;
  const estimate = e2eMs(nowRobotMonoMs + audioJitterMs, captureMonoMs);
  return {
    e2e: round(estimate, 3),
    jitterBuffer: round(audioJitterMs, 3),
    decode: 0,
    playout: 0,
    fps: 0,
    packetsReceived: Number(audio.packetsReceived || 0),
    packetsLost: Number(audio.packetsLost || 0),
  };
}

// --------------------------------------------------------------------------
// Data link, control events and telemetry
// --------------------------------------------------------------------------

function createDataLink() {
  dataLink = new DataLink({
    sendOffer: (endpoint, sdp, options) => signaling.sendOffer(endpoint, sdp, options),
    sendCandidate: (endpoint, candidate, mid) => signaling.sendCandidate(endpoint, candidate, mid),
    onStateChange: (pcState) => {
      state.data.pcState = pcState;
      if (pcState !== 'connected' && state.controlToken) {
        triggerSafetyStop('data_pc_' + pcState);
      }
      scheduleRender();
    },
    onError: (kind, error) => appendLog(`Data ${kind}: ${safeError(error)}`),
    onBye: (message) => appendLog(`Data 会话结束: ${message.reason || 'bye'}`),
    onRebuild: () => resetDataConnectionState(),
    onNotice: (text) => appendLog(text),
    onChannel: (label, status) => handleDataChannel(label, status),
    onControlMessage: (message) => handleControlMessage(message),
    onTelemetryState: (message) => handleTelemetryState(message),
    onMapChunk: (data) => handleMapChunk(data),
  });
}

function resetDataConnectionState() {
  state.data.channels = {
    control: 'connecting', motion: 'connecting',
    'telemetry-state': 'connecting', 'telemetry-map': 'connecting',
  };
  state.data.authenticated = false;
  state.data.authReason = '';
  state.controlToken = 0;
  state.manualStop = true;
  state.deadmanTripped = true;
  state.telemetry = null;
  state.lastHealth = null;
  resetMapState();
  resetNavState();
  stopPtt();
  rejectPending('reconnecting');
  appendLog('Data 连接重建中…');
  scheduleRender();
}

function handleDataChannel(label, status) {
  if (!(label in state.data.channels)) return;
  state.data.channels[label] = status;
  if (label === 'control') {
    if (status === 'open') {
      appendLog('control 通道已打开');
      sendAuth();
    } else {
      state.data.authenticated = false;
      state.data.authReason = 'control_closed';
      rejectPending('disconnected');
      if (state.controlToken) triggerSafetyStop('control_closed');
      appendLog('control 通道已关闭');
    }
  } else if (label === 'telemetry-state') {
    if (status === 'open') {
      state.telemetry = null;
    }
  }
  scheduleRender();
  ensureMotionLoop();
}

function rejectPending(reason) {
  for (const [id, entry] of state.pending) {
    clearTimeout(entry.timer);
    state.pending.delete(id);
    entry.reject(makeControlError(reason, '连接已关闭'));
  }
}

function dispatchControlRequest({
  type, fields = {}, timeoutMs = 2500, noAuthCheck = false, checkRole = true,
  prefix = type,
}) {
  if (!dataLink || !dataLink.controlOpen) {
    return Promise.reject(makeControlError('disconnected', '控制通道未连接'));
  }
  if (!noAuthCheck && !state.data.authenticated) {
    return Promise.reject(makeControlError('unauthorized', '控制通道未认证'));
  }
  if (checkRole && type !== 'auth' && !roleAllows(state.role, type)) {
    return Promise.reject(makeControlError('forbidden', `角色 ${state.role} 无权发送 ${type}`));
  }
  const requestId = requestIdFor(++state.requestCounter, prefix);
  let payload;
  try {
    payload = buildControlEvent(type, {
      sessionId: state.sessionId,
      requestId,
      ...fields,
    });
  } catch (error) {
    return Promise.reject(makeControlError('invalid_message', safeError(error)));
  }
  return new Promise((resolve, reject) => {
    const timer = setTimeout(() => {
      if (!state.pending.has(requestId)) return;
      state.pending.delete(requestId);
      reject(makeControlError('timeout', '请求超时'));
    }, timeoutMs);
    state.pending.set(requestId, { resolve, reject, timer, type });
    if (!dataLink.sendControl(payload)) {
      clearTimeout(timer);
      state.pending.delete(requestId);
      reject(makeControlError('disconnected', '控制通道未连接'));
    }
  });
}

function sendControlRequest(type, fields = {}, options = {}) {
  return dispatchControlRequest({ type, fields, ...options });
}

// Acceptance/debug helper: sends a control request without the UI-side role
// filter so a test can prove the Data node rejects an out-of-role request.
// The server remains the security boundary; nothing is logged with tokens.
function sendRawControl(type, fields = {}, { timeoutMs = 2500 } = {}) {
  return dispatchControlRequest({
    type,
    fields,
    timeoutMs,
    noAuthCheck: true,
    checkRole: false,
    prefix: `raw-${type}`,
  });
}

async function sendAuth() {
  if (!state.ready || !state.token || !state.sessionId) return;
  if (!dataLink || !dataLink.controlOpen) return;
  if (state.data.authInFlight) {
    state.data.authDirty = true;
    return;
  }
  state.data.authInFlight = true;
  state.data.authDirty = false;
  const token = state.token;
  try {
    const reply = await sendControlRequest('auth', { session_token: token }, {
      timeoutMs: 3000,
      noAuthCheck: true,
      prefix: 'auth',
    });
    if (reply.accepted) {
      state.data.authenticated = true;
      state.data.authReason = '';
      appendLog('控制通道已认证');
    } else {
      state.data.authenticated = false;
      state.data.authReason = reply.reason || reply.detail || 'unauthorized';
      appendLog(`控制通道认证失败: ${describeReason(state.data.authReason)}`);
    }
  } catch (error) {
    state.data.authenticated = false;
    state.data.authReason = error.code || 'timeout';
    appendLog(`控制通道认证失败: ${describeReason(state.data.authReason)}`);
  } finally {
    state.data.authInFlight = false;
    scheduleRender();
    if (state.data.authDirty || token !== state.token) {
      sendAuth();
    }
  }
}

function handleControlMessage(message) {
  if (!message || typeof message !== 'object') return;
  const type = message.type || '';
  const requestId = message.request_id;
  let resolved = false;
  if (requestId && state.pending.has(requestId)) {
    const entry = state.pending.get(requestId);
    clearTimeout(entry.timer);
    state.pending.delete(requestId);
    resolved = true;
    entry.resolve(message);
  }
  const beforeMode = state.control.authority_mode;
  const beforeEstop = state.control.estop_latched;
  const beforeArmed = state.control.motion_armed;
  const beforeReject = state.control.last_reject_reason;
  state.control = mergeControlState(state.control, message);
  if (type === 'auth_result' && !resolved) {
    state.data.authenticated = Boolean(message.accepted);
    state.data.authReason = message.accepted ? '' : (message.reason || message.detail || '');
  }
  if (type === 'takeover_result' && message.accepted) {
    if (Number(message.control_token) > 0) {
      state.controlToken = Number(message.control_token) >>> 0;
      state.manualStop = false;
      state.deadmanTripped = false;
    }
    if (state.control.authority_mode === 'REMOTE' && !state.control.active_controller_id) {
      state.control.active_controller_id = state.sessionId;
    }
  }
  if (type === 'recover_result' && message.accepted) {
    if (Number(message.control_token) > 0) {
      state.controlToken = Number(message.control_token) >>> 0;
      state.manualStop = false;
      state.deadmanTripped = false;
    }
  }
  if (type === 'release_result' && message.accepted) {
    state.controlToken = 0;
  }
  if (type === 'estop_result' && message.accepted) {
    state.controlToken = 0;
    state.manualStop = true;
    state.deadmanTripped = true;
  }
  if (type === 'force_release_result' && message.accepted) {
    state.controlToken = 0;
    state.manualStop = true;
    state.deadmanTripped = true;
  }
  if (type === 'nav_goal_result' || type === 'nav_cancel_result') {
    state.nav.lastResult = makeNavResult({
      type,
      accepted: Boolean(message.accepted),
      reason: message.reason || '',
      detail: message.detail || '',
      navState: message.nav_state || '',
      activeGoalId: message.active_goal_id || '',
      waypointCount: Number(message.waypoint_count) || 0,
    });
    appendLog(`导航结果: ${describeNavResult(state.nav.lastResult)}`);
  }
  if (type === 'state' || type === 'status_result') {
    if (state.controlToken) {
      if (state.control.authority_mode !== 'REMOTE' ||
        (state.control.active_controller_id &&
          state.control.active_controller_id !== state.sessionId) ||
        state.control.estop_latched || !state.control.motion_armed) {
        state.controlToken = 0;
      }
    }
    if (state.control.authority_mode === 'SAFE_STOP' ||
      state.control.authority_mode === 'AUTO') {
      state.manualStop = false;
      state.deadmanTripped = false;
    }
    if (state.control.authority_mode !== 'REMOTE') {
      stopPtt();
    }
  }
  if (type === 'state' &&
    (beforeMode !== state.control.authority_mode ||
      beforeEstop !== state.control.estop_latched ||
      beforeArmed !== state.control.motion_armed ||
      (state.control.last_reject_reason &&
        beforeReject !== state.control.last_reject_reason))) {
    appendLog(`控制状态: ${authorityLabel(state.control.authority_mode)}` +
      ` estop=${state.control.estop_latched ? '锁存' : 'OK'}` +
      ` armed=${state.control.motion_armed ? '是' : '否'}` +
      (state.control.last_transition_reason ? ` (${state.control.last_transition_reason})` : '') +
      (state.control.last_reject_reason ? ` reject=${state.control.last_reject_reason}` : ''));
  }
  if (type === 'error') {
    appendLog(`控制错误: ${message.error || 'error'}${message.message ? ` (${message.message})` : ''}`);
  }
  scheduleRender();
  ensureMotionLoop();
}

function handleTelemetryState(message) {
  const result = applyTelemetryState(state.telemetry, message);
  if (!result.accepted) return;
  state.telemetry = result.state;
  if (result.state.health) state.lastHealth = result.state.health;
  scheduleRender();
}

// --------------------------------------------------------------------------
// Maps (telemetry-map), perception (av-perception) and overlay drawing
// --------------------------------------------------------------------------

let lastLoggedMapReject = '';
const perceptionMaskCache = new WeakMap();
const perceptionDepthCache = new WeakMap();
const TRACK_RGB = [
  [86, 200, 255], [255, 180, 84], [255, 105, 120],
  [140, 220, 120], [190, 150, 255], [255, 220, 90],
];

function trackRgb(trackId) {
  const index = Math.abs(Number(trackId) || 0) % TRACK_RGB.length;
  return TRACK_RGB[index];
}

function currentRobotNowMs() {
  if (state.av.clock.valid) return performance.now() + state.av.clock.offset_ms;
  const meta = state.av.matchedFrame?.meta;
  const captureNs = Number(meta?.capture_ts_mono_ns);
  return Number.isFinite(captureNs) ? captureNs / 1e6 : null;
}

function handleMapChunk(data) {
  const result = state.maps.assembler.accept(data);
  if (result.status === 'rejected') {
    state.maps.rejected += 1;
    const reason = result.reason || 'rejected';
    if (reason !== lastLoggedMapReject) {
      lastLoggedMapReject = reason;
      appendLog(`地图分块被丢弃: ${reason}`);
    }
    return;
  }
  if (result.status === 'stale') {
    state.maps.stale += 1;
    return;
  }
  if (result.status === 'complete') {
    const snapshot = { ...result.snapshot, receivedAtMs: performance.now() };
    state.maps[snapshot.kind] = snapshot;
    state.maps[snapshot.kind + 'Image'] = null;
    const token = ++state.maps.decodeTokens[snapshot.kind];
    decodeMapSnapshot(snapshot, token).catch((error) => {
      appendLog(`地图解码失败: ${safeError(error)}`);
    });
    scheduleRender();
  }
}

async function decodePngPayload(payload) {
  const blob = new Blob([payload], { type: 'image/png' });
  if (typeof createImageBitmap === 'function') {
    return createImageBitmap(blob);
  }
  return new Promise((resolve, reject) => {
    const url = URL.createObjectURL(blob);
    const image = new Image();
    image.onload = () => { URL.revokeObjectURL(url); resolve(image); };
    image.onerror = () => { URL.revokeObjectURL(url); reject(new Error('png decode failed')); };
    image.src = url;
  });
}

function buildCostmapCanvas(snapshot) {
  const decoded = decodeCostmapRgba(snapshot);
  if (!decoded) throw new Error('invalid raw_u8 costmap');
  const canvas = document.createElement('canvas');
  canvas.width = decoded.width;
  canvas.height = decoded.height;
  const context = canvas.getContext('2d');
  if (!context) throw new Error('no 2d context for costmap');
  context.putImageData(new ImageData(decoded.rgba, decoded.width, decoded.height), 0, 0);
  return canvas;
}

async function decodeMapSnapshot(snapshot, token) {
  const kind = snapshot.kind;
  try {
    const image = snapshot.encoding === 'png'
      ? await decodePngPayload(snapshot.payload)
      : buildCostmapCanvas(snapshot);
    if (state.maps.decodeTokens[kind] !== token) return;
    if (state.maps[kind] !== snapshot) return;
    state.maps[kind + 'Image'] = image;
    scheduleRender();
  } catch (error) {
    if (state.maps.decodeTokens[kind] === token) state.maps.decodeErrors += 1;
    appendLog(`${kind === 'global' ? '全局地图' : '局部代价地图'}解码失败: ${safeError(error)}`);
  }
}

function handlePerceptionMessage(data) {
  const parsed = parsePerceptionMessage(data);
  if (!parsed.ok) {
    state.perception.parseErrors += 1;
    state.perception.lastError = parsed.reason;
    if (state.perception.parseErrors === 1 || state.perception.parseErrors % 100 === 0) {
      appendLog(`感知消息无效: ${parsed.reason}`);
    }
    return;
  }
  state.perception.channelOpen = true;
  state.av.perceptionChannelOpen = true;
  const accepted = acceptPerceptionMessage(state.perception.message, parsed.message);
  if (!accepted.accepted) {
    state.perception.rejected += 1;
    return;
  }
  state.perception.message = parsed.message;
  state.perception.acceptedCount += 1;
  scheduleRender();
}

function refreshPerceptionOverlay() {
  const overlay = evaluatePerception({
    perception: state.perception.message,
    displayFrame: state.av.matchedFrame?.meta || null,
    displayRtpTimestamp: state.av.matchedFrame?.rtpTimestamp ?? null,
    nowRobotMs: currentRobotNowMs(),
    mode: state.perception.mode,
  });
  state.perception.overlay = overlay;
  return overlay;
}

function videoImageMapper(width, height, message) {
  const k = message.meta?.k || {};
  const seg = message.meta?.seg || {};
  const srcW = Number(k.width) || Number(seg.image_width) || 1536;
  const srcH = Number(k.height) || Number(seg.image_height) || 864;
  const scale = Math.min(width / srcW, height / srcH);
  const offsetX = (width - srcW * scale) / 2;
  const offsetY = (height - srcH * scale) / 2;
  return {
    scale, offsetX, offsetY, srcW, srcH,
    x: (value) => offsetX + value * scale,
    y: (value) => offsetY + value * scale,
  };
}

function drawPerceptionMask(context, message, index, object, mapper, rgb) {
  let cache = perceptionMaskCache.get(message);
  if (!cache) { cache = new Map(); perceptionMaskCache.set(message, cache); }
  let entry = cache.get(index);
  if (entry === undefined) {
    entry = null;
    const mask = decodeObjectMask(message, object);
    if (mask) {
      const rect = maskImageRect(mask, message.meta);
      if (rect) {
        const canvas = document.createElement('canvas');
        canvas.width = mask.w;
        canvas.height = mask.h;
        const maskContext = canvas.getContext('2d');
        if (maskContext) {
          const imageData = maskContext.createImageData(mask.w, mask.h);
          for (let i = 0; i < mask.data.length; i += 1) {
            if (!mask.data[i]) continue;
            imageData.data[i * 4] = rgb[0];
            imageData.data[i * 4 + 1] = rgb[1];
            imageData.data[i * 4 + 2] = rgb[2];
            imageData.data[i * 4 + 3] = 255;
          }
          maskContext.putImageData(imageData, 0, 0);
          entry = { rect, canvas };
        }
      }
    }
    cache.set(index, entry);
  }
  if (!entry) return;
  const x = mapper.x(entry.rect.x);
  const y = mapper.y(entry.rect.y);
  const w = entry.rect.w * mapper.scale;
  const h = entry.rect.h * mapper.scale;
  context.save();
  context.globalAlpha = 0.42;
  context.drawImage(entry.canvas, x, y, w, h);
  context.restore();
}

function drawDepthPanel(context, message, width, height) {
  if (!message.depth || !(message.depthWidth > 0) || !(message.depthHeight > 0)) return;
  let canvas = perceptionDepthCache.get(message);
  if (canvas === undefined) {
    canvas = null;
    const rgba = depthToRgba(message.depth, message.depthWidth, message.depthHeight);
    if (rgba) {
      const element = document.createElement('canvas');
      element.width = message.depthWidth;
      element.height = message.depthHeight;
      const depthContext = element.getContext('2d');
      if (depthContext) {
        depthContext.putImageData(
          new ImageData(rgba, message.depthWidth, message.depthHeight), 0, 0);
        canvas = element;
      }
    }
    perceptionDepthCache.set(message, canvas);
  }
  if (!canvas) return;
  const panelWidth = Math.min(150, Math.max(80, width * 0.24));
  const panelHeight = panelWidth * message.depthHeight / message.depthWidth;
  const x = width - panelWidth - 12;
  const y = height - panelHeight - 12;
  context.save();
  context.globalAlpha = 0.8;
  context.drawImage(canvas, x, y, panelWidth, panelHeight);
  context.globalAlpha = 1;
  context.strokeStyle = 'rgba(230, 238, 245, 0.45)';
  context.lineWidth = 1;
  context.strokeRect(x + 0.5, y + 0.5, panelWidth - 1, panelHeight - 1);
  context.fillStyle = '#e6eef5';
  context.font = '10px ui-monospace, SFMono-Regular, Menlo, monospace';
  context.textBaseline = 'top';
  context.fillText('depth mm', x + 4, y + 4);
  context.restore();
}

function drawPerceptionOverlay(context, width, height, message, overlay) {
  if (!message || !overlay || !overlay.drawable) return;
  const mapper = videoImageMapper(width, height, message);
  const decisions = Array.isArray(overlay.objects) ? overlay.objects : [];
  context.save();
  context.font = '11px ui-monospace, SFMono-Regular, Menlo, monospace';
  context.textBaseline = 'top';
  if (overlay.drawMasks || overlay.mode === 'matched') {
    for (let index = 0; index < decisions.length; index += 1) {
      const decision = decisions[index];
      const object = message.objects[index];
      if (!decision || !decision.drawable || !object) continue;
      const rgb = trackRgb(object.track_id);
      if (overlay.drawMasks && decision.maskable) {
        drawPerceptionMask(context, message, index, object, mapper, rgb);
      }
      if (!decision.box) continue;
      const [x1, y1, x2, y2] = decision.box;
      const left = mapper.x(x1);
      const top = mapper.y(y1);
      const right = mapper.x(x2);
      const bottom = mapper.y(y2);
      context.strokeStyle = `rgb(${rgb[0]}, ${rgb[1]}, ${rgb[2]})`;
      context.lineWidth = 2;
      context.strokeRect(left, top, right - left, bottom - top);
      const label = `#${object.track_id} ${object.class_name || 'object'}` +
        ` ${Math.round((Number(object.confidence) || 0) * 100)}%`;
      const labelWidth = Math.min(right - left, Math.max(60, label.length * 6.5));
      const labelTop = Math.max(0, top - 15);
      context.fillStyle = `rgb(${rgb[0]}, ${rgb[1]}, ${rgb[2]})`;
      context.fillRect(left, labelTop, labelWidth, 15);
      context.fillStyle = '#04131a';
      context.fillText(label, left + 3, labelTop + 2);
    }
    if (overlay.drawDepth) drawDepthPanel(context, message, width, height);
  } else if (overlay.mode === 'live') {
    for (let index = 0; index < decisions.length; index += 1) {
      const decision = decisions[index];
      const object = message.objects[index];
      if (!decision || !decision.drawable || !object) continue;
      const rgb = trackRgb(object.track_id);
      const color = `rgb(${rgb[0]}, ${rgb[1]}, ${rgb[2]})`;
      context.strokeStyle = color;
      context.lineWidth = 2;
      if (decision.box) {
        const [x1, y1, x2, y2] = decision.box;
        const left = mapper.x(x1);
        const top = mapper.y(y1);
        const right = mapper.x(x2);
        const bottom = mapper.y(y2);
        context.setLineDash(decision.gate === 'warn' ? [6, 4] : []);
        context.strokeRect(left, top, right - left, bottom - top);
        context.setLineDash([]);
      }
      if (decision.pixel) {
        const cx = mapper.x(decision.pixel[0]);
        const cy = mapper.y(decision.pixel[1]);
        context.beginPath();
        context.arc(cx, cy, 4, 0, Math.PI * 2);
        context.fillStyle = color;
        context.fill();
      }
      const label = `#${object.track_id} ${object.class_name || 'object'}` +
        ` ±${formatNumber(decision.residualPx, 1)}px ${decision.gate}`;
      if (decision.pixel) {
        const labelX = mapper.x(decision.pixel[0]) + 8;
        const labelY = Math.max(0, mapper.y(decision.pixel[1]) - 16);
        context.fillStyle = 'rgba(4, 10, 16, 0.72)';
        context.fillRect(labelX - 2, labelY, label.length * 6.5 + 6, 15);
        context.fillStyle = color;
        context.fillText(label, labelX, labelY + 2);
      }
    }
  }
  context.restore();
}

function drawMaps() {
  if (!el['global-map'] && !el['local-map']) return;
  const nowRobotMs = currentRobotNowMs();
  for (const kind of ['global', 'local']) {
    const canvas = el[kind === 'global' ? 'global-map' : 'local-map'];
    if (!canvas) continue;
    const rect = canvas.getBoundingClientRect();
    const width = Math.round(rect.width);
    const height = Math.round(rect.height);
    if (width < 2 || height < 2) continue;
    const dpr = Math.min(2, window.devicePixelRatio || 1);
    const pixelWidth = Math.round(width * dpr);
    const pixelHeight = Math.round(height * dpr);
    if (canvas.width !== pixelWidth || canvas.height !== pixelHeight) {
      canvas.width = pixelWidth;
      canvas.height = pixelHeight;
    }
    const context = canvas.getContext('2d');
    if (!context) continue;
    context.setTransform(dpr, 0, 0, dpr, 0, 0);
    const snapshot = state.maps[kind];
    const image = state.maps[kind + 'Image'];
    const toFrame = kind === 'global'
      ? (snapshot?.frameId || 'map') : (snapshot?.frameId || 'odom');
    const mapToOdom = kind === 'local'
      ? (snapshot?.mapToOdom || null)
      : (state.maps.local?.mapToOdom || null);
    const scene = buildMapScene({
      telemetry: state.telemetry,
      perception: state.perception.message,
      nowRobotMs,
      toFrame,
      mapToOdom,
      localMap: state.maps.local,
      policy: state.perception.message?.policy || null,
      draft: state.nav.draft,
    });
    drawMapScene(context, {
      width, height, snapshot, image, scene,
      placeholder: kind === 'global' ? '等待全局地图快照…' : '等待局部代价地图快照…',
    });
  }
}

// --------------------------------------------------------------------------
// Control actions
// --------------------------------------------------------------------------

async function runAction(name, type, fields, options) {
  if (state.busyAction) return;
  state.busyAction = name;
  render();
  appendLog(`${name} 请求…`);
  try {
    const reply = await sendControlRequest(type, fields || {}, options || {});
    if (reply.accepted) {
      appendLog(`${name} 已接受`);
    } else {
      appendLog(`${name} 被拒绝: ${describeReason(reply.reason || reply.detail)}`);
    }
    return reply;
  } catch (error) {
    appendLog(`${name} 失败: ${describeReason(error.code || error.message)}`);
    return null;
  } finally {
    state.busyAction = '';
    render();
    ensureMotionLoop();
  }
}

async function requestTakeover() {
  const reply = await runAction('接管', 'takeover_request', {}, { timeoutMs: 6000 });
  if (reply?.accepted) {
    if (Number(reply.control_token) > 0) {
      state.controlToken = Number(reply.control_token) >>> 0;
    }
    state.manualStop = false;
    state.deadmanTripped = false;
    if (!state.control.active_controller_id) {
      state.control.active_controller_id = state.sessionId;
    }
  }
  render();
  ensureMotionLoop();
}

async function requestRelease() {
  const reply = await runAction('释放', 'release_request', {});
  if (reply?.accepted) {
    state.controlToken = 0;
    state.manualStop = true;
    stopPtt();
  }
  render();
  ensureMotionLoop();
}

async function requestRecover(target) {
  const reply = await runAction(
    target === 'auto' ? '恢复 AUTO' : '恢复 REMOTE',
    'recover_request', { target },
    { timeoutMs: target === 'remote' ? 6000 : 2500 });
  if (reply?.accepted) {
    if (Number(reply.control_token) > 0) {
      state.controlToken = Number(reply.control_token) >>> 0;
    }
    state.manualStop = false;
    state.deadmanTripped = false;
  }
  render();
  ensureMotionLoop();
}

async function requestRearm() {
  await runAction('重新武装', 'rearm_request', {});
  render();
}

async function requestEstop() {
  // Stop locally before waiting: the E-stop must not depend on a reply, and
  // it must not be blocked by another request being in flight.
  sendStopFrame();
  state.controlToken = 0;
  state.manualStop = true;
  state.deadmanTripped = true;
  stopPtt();
  stopMotionLoop();
  appendLog('E-stop 请求…');
  render();
  try {
    const reply = await sendControlRequest('estop_request', {
      reason: 'web_console_estop',
    }, { timeoutMs: 2500 });
    appendLog(reply.accepted
      ? 'E-stop 已锁存'
      : `E-stop 被拒绝: ${describeReason(reply.reason || reply.detail)}`);
  } catch (error) {
    appendLog(`E-stop 失败: ${describeReason(error.code || error.message)}`);
  }
  render();
}

async function requestForceRelease() {
  const reply = await runAction('强制释放', 'force_release_request', {});
  if (reply?.accepted) {
    state.controlToken = 0;
    state.manualStop = true;
    state.deadmanTripped = true;
    stopPtt();
  }
  render();
  ensureMotionLoop();
}

async function requestMediaAction(action) {
  const labels = { hold: '保持兜底', retry: '重试主路径', auto: '恢复自动' };
  const label = labels[action] || action;
  mediaActionStatus = `${label} 请求…`;
  scheduleRender();
  const reply = await runAction(`媒体降级 ${label}`, 'media_action_request', {
    action,
    target: 'all',
  });
  if (reply) {
    mediaActionStatus = reply.accepted
      ? `已发送: ${label}`
      : `被拒绝: ${describeReason(reply.reason || reply.detail)}`;
  }
  scheduleRender();
}

function navActionGating() {
  const caps = state.caps || computeCapabilities();
  return navDraftActionGating({
    caps,
    draftLength: state.nav.draft.length,
    busy: Boolean(state.nav.busy),
  });
}

function handleMapClick(kind, canvas, clientX, clientY) {
  const gating = navActionGating();
  if (!gating.canEdit) {
    appendLog(`无法添加目标点: ${gating.editReason}`);
    scheduleRender();
    return;
  }
  const snapshot = state.maps[kind];
  const rect = canvas && typeof canvas.getBoundingClientRect === 'function'
    ? canvas.getBoundingClientRect() : null;
  if (!snapshot || !rect || rect.width < 2 || rect.height < 2) {
    appendLog('无法添加目标点: 地图快照尚未就绪');
    scheduleRender();
    return;
  }
  const result = mapClickToNavPoint({
    kind,
    canvasX: clientX - rect.left,
    canvasY: clientY - rect.top,
    canvasWidth: rect.width,
    canvasHeight: rect.height,
    snapshot,
    mapToOdom: kind === 'local' ? snapshot.mapToOdom : null,
  });
  if (!result.ok) {
    appendLog(`无法添加目标点: ${describeNavReason(result.reason)}`);
    scheduleRender();
    return;
  }
  const added = addNavDraftPoint(state.nav.draft, result.point);
  if (!added.ok) {
    appendLog(`无法添加目标点: ${describeNavReason(added.reason)}`);
    scheduleRender();
    return;
  }
  state.nav.draft = added.draft;
  appendLog(`已添加目标点 #${state.nav.draft.length}` +
    (kind === 'local' ? '（局部代价地图经 map_to_odom 换算）' : '') +
    `: (${formatNumber(result.point.x, 2)}, ${formatNumber(result.point.y, 2)})`);
  scheduleRender();
}

function handleNavDraftAction(action, index = -1) {
  const gating = navActionGating();
  if (!gating.canEdit) {
    appendLog(`无法编辑目标点: ${gating.editReason}`);
    return;
  }
  if (action === 'clear') {
    state.nav.draft = clearNavDraft();
    appendLog('已清空目标点草稿');
    scheduleRender();
    return;
  }
  let result;
  if (action === 'remove') result = removeNavDraftPoint(state.nav.draft, index);
  else if (action === 'up') result = moveNavDraftPoint(state.nav.draft, index, -1);
  else if (action === 'down') result = moveNavDraftPoint(state.nav.draft, index, 1);
  else return;
  if (!result.ok) {
    appendLog(`编辑目标点失败: ${describeNavReason(result.reason)}`);
    return;
  }
  state.nav.draft = result.draft;
  scheduleRender();
}

async function requestNavGoal() {
  const gating = navActionGating();
  if (!gating.canSendGoal && !gating.canSendCruise) {
    appendLog(`无法发送目标点: ${gating.sendGoalReason || gating.sendCruiseReason}`);
    return;
  }
  if (state.nav.busy) return;
  const poses = state.nav.draft.map((point) => ({ x: point.x, y: point.y }));
  state.nav.busy = 'goal';
  render();
  appendLog(`发送${poses.length === 1 ? '目标点' : '巡航'}（${poses.length} 点）…`);
  try {
    const reply = await sendControlRequest('nav_goal_request', {
      frame_id: 'map',
      poses,
    }, { timeoutMs: 8000, prefix: 'nav-goal' });
    if (reply && reply.accepted) {
      state.nav.draft = clearNavDraft();
    }
  } catch (error) {
    const reason = error.code || 'timeout';
    state.nav.lastResult = makeNavResult({
      type: 'nav_goal_result',
      reason,
      detail: error.message || '',
      waypointCount: poses.length,
    });
    appendLog(`发送目标点失败: ${describeNavResult(state.nav.lastResult)}`);
  } finally {
    state.nav.busy = '';
    render();
    drawMaps();
  }
}

async function requestNavCancel() {
  const gating = navActionGating();
  if (!gating.canCancel) {
    appendLog(`无法取消导航: ${gating.cancelReason}`);
    return;
  }
  if (state.nav.busy) return;
  state.nav.busy = 'cancel';
  render();
  appendLog('取消导航请求…');
  try {
    await sendControlRequest('nav_cancel_request', {}, {
      timeoutMs: 5000,
      prefix: 'nav-cancel',
    });
  } catch (error) {
    state.nav.lastResult = makeNavResult({
      type: 'nav_cancel_result',
      reason: error.code || 'timeout',
      detail: error.message || '',
    });
    appendLog(`取消导航失败: ${describeNavResult(state.nav.lastResult)}`);
  } finally {
    state.nav.busy = '';
    render();
  }
}

function renderNavDraftList(gating) {
  const node = el['nav-draft-list'];
  if (!node) return;
  const draft = state.nav.draft;
  const signature = draft.map((point) => `${point.x.toFixed(4)},${point.y.toFixed(4)}`).join('|') +
    `|${gating.canEdit ? 'edit' : 'locked'}|${draft.length}`;
  if (node.dataset.signature === signature) return;
  node.dataset.signature = signature;
  node.textContent = '';
  draft.forEach((point, index) => {
    const item = document.createElement('li');
    item.dataset.index = String(index);
    const label = document.createElement('span');
    label.className = 'mono small';
    label.textContent = describeNavPoint(point, index);
    item.appendChild(label);
    const actions = [
      ['up', '上移', index === 0],
      ['down', '下移', index === draft.length - 1],
      ['remove', '删除', false],
    ];
    for (const [action, text, boundary] of actions) {
      const button = document.createElement('button');
      button.type = 'button';
      button.className = 'mini';
      button.textContent = text;
      button.dataset.navAction = action;
      button.dataset.index = String(index);
      button.disabled = !gating.canEdit || boundary;
      if (!gating.canEdit) button.title = gating.editReason;
      item.appendChild(button);
    }
    node.appendChild(item);
  });
}
function requestManualStop() {
  sendStopFrame();
  state.controlToken = 0;
  state.manualStop = true;
  state.deadmanTripped = true;
  stopPtt();
  stopMotionLoop();
  appendLog('已发送安全停止（deadman=false）');
  render();
}

function triggerSafetyStop(reason) {
  if (state.controlToken) {
    sendStopFrame();
    appendLog(`安全停止触发: ${reason}`);
  }
  state.controlToken = 0;
  state.manualStop = true;
  state.deadmanTripped = true;
  stopPtt();
  stopMotionLoop();
  scheduleRender();
}

function ensureMotionLoop() {
  const caps = state.caps || computeCapabilities();
  const canSend = Boolean(caps && caps.canSendMotion && !state.manualStop &&
    !state.deadmanTripped && state.focused && state.visible);
  if (canSend) {
    if (motionTimer === null) {
      motionTimer = setInterval(sendMotionTick, 50);
    }
  } else if (motionTimer !== null) {
    clearInterval(motionTimer);
    motionTimer = null;
  }
}

function stopMotionLoop() {
  if (motionTimer !== null) {
    clearInterval(motionTimer);
    motionTimer = null;
  }
}

function sendStopFrame() {
  if (!dataLink || !state.controlToken) return false;
  motionSeq = (motionSeq + 1) >>> 0;
  const frame = encodeMotionFrame({
    sequence: motionSeq,
    controlToken: state.controlToken,
    senderMonoMs: Math.floor(performance.now()) >>> 0,
    linear: 0, steering: 0, angular: 0, gimbalPan: 0, gimbalTilt: 0,
    deadman: false,
    enable: false,
  });
  return dataLink.sendMotion(frame);
}

function sendMotionTick() {
  const caps = state.caps || computeCapabilities();
  if (!caps || !caps.canSendMotion || state.manualStop ||
    state.deadmanTripped || !state.focused || !state.visible) {
    stopMotionLoop();
    return;
  }
  const sample = input ? input.sample() : { linear: 0, steering: 0, angular: 0, gimbalPan: 0, gimbalTilt: 0 };
  motionSeq = (motionSeq + 1) >>> 0;
  const frame = encodeMotionFrame({
    sequence: motionSeq,
    controlToken: state.controlToken,
    senderMonoMs: Math.floor(performance.now()) >>> 0,
    linear: sample.linear,
    steering: sample.steering,
    angular: sample.angular,
    gimbalPan: sample.gimbalPan,
    gimbalTilt: sample.gimbalTilt,
    deadman: true,
    enable: true,
  });
  if (dataLink && dataLink.sendMotion(frame)) {
    framesSent += 1;
    framesSentRemote += 1;
  }
}

function computeCapabilities() {
  return deriveCapabilities({
    role: state.role,
    controlReady: state.data.authenticated &&
      state.data.channels.control === 'open' && state.data.pcState === 'connected',
    motionReady: state.data.channels.motion === 'open' &&
      state.data.pcState === 'connected',
    avControlReady: state.av.controlOpen,
    audioEnabled: state.av.audio ? state.av.audio.enabled !== false : true,
    state: state.control,
    controlToken: state.controlToken,
    sessionId: state.sessionId,
    focused: state.focused,
    visible: state.visible,
    navGoalActive: hasActiveNavGoal({ telemetry: state.telemetry, control: state.control }),
  });
}

// --------------------------------------------------------------------------
// Microphone, PTT and robot audio controls
// --------------------------------------------------------------------------

async function ensureMicTrack() {
  if (micTrack) return true;
  if (!navigator.mediaDevices || typeof navigator.mediaDevices.getUserMedia !== 'function') {
    appendLog('浏览器不支持麦克风采集');
    return false;
  }
  try {
    micStream = await navigator.mediaDevices.getUserMedia({
      audio: {
        echoCancellation: true,
        noiseSuppression: true,
        autoGainControl: true,
      },
    });
    micTrack = micStream.getAudioTracks()[0] || null;
    if (!micTrack) return false;
    micTrack.enabled = false;
    const attached = await avLink?.setMicrophoneTrack(micTrack);
    if (!attached) {
      appendLog('无法把麦克风轨道附加到 AV 连接');
      return false;
    }
    return true;
  } catch (error) {
    appendLog(`麦克风不可用: ${safeError(error)}`);
    return false;
  }
}

function releaseMic() {
  if (micTrack) {
    micTrack.enabled = false;
    try { micTrack.stop(); } catch (error) { /* already stopped */ }
  }
  if (micStream) {
    for (const track of micStream.getTracks()) {
      try { track.stop(); } catch (error) { /* already stopped */ }
    }
  }
  micTrack = null;
  micStream = null;
  if (avLink?.audioTransceiver?.sender) {
    avLink.audioTransceiver.sender.replaceTrack(null).catch(() => {});
  }
}

function syncMicrophoneEnabled() {
  if (!micTrack) return;
  const allowed = state.caps?.canAudioControl && state.av.controlOpen &&
    (state.role === 'operator' || state.role === 'admin');
  let enabled = false;
  if (allowed && !state.micMuted) {
    enabled = state.fullDuplex || state.pttActive;
  }
  micTrack.enabled = enabled;
}

async function startPtt() {
  if (!state.caps?.canAudioControl || state.pttActive) return;
  const ready = await ensureMicTrack();
  if (!ready) return;
  state.pttActive = true;
  syncMicrophoneEnabled();
  avLink?.sendControl({ type: 'audio_control', ptt_active: true });
  scheduleRender();
}

function stopPtt() {
  if (!state.pttActive) {
    syncMicrophoneEnabled();
    return;
  }
  state.pttActive = false;
  avLink?.sendControl({ type: 'audio_control', ptt_active: false });
  syncMicrophoneEnabled();
  scheduleRender();
}

function applyFullDuplex(enabled) {
  if (!state.caps?.canAudioControl) return;
  state.fullDuplex = enabled;
  if (enabled) {
    ensureMicTrack().then(() => {
      syncMicrophoneEnabled();
      avLink?.sendControl({ type: 'audio_control', ptt_mode: false });
    }).catch((error) => appendLog(`麦克风不可用: ${safeError(error)}`));
  } else {
    state.pttActive = false;
    avLink?.sendControl({ type: 'audio_control', ptt_mode: true, ptt_active: false });
    syncMicrophoneEnabled();
  }
  scheduleRender();
}

function applyMicMuted(muted) {
  if (!state.caps?.canAudioControl) return;
  state.micMuted = muted;
  avLink?.sendControl({ type: 'audio_control', mic_muted: muted });
  syncMicrophoneEnabled();
  scheduleRender();
}

function applySpeakerMuted(muted) {
  if (!state.caps?.canAudioControl) return;
  state.speakerMuted = muted;
  avLink?.sendControl({ type: 'audio_control', speaker_muted: muted });
  scheduleRender();
}

function applyRobotVolume(volume) {
  if (!state.caps?.canAudioControl) return;
  state.robotVolume = clamp(volume, 0, 1);
  avLink?.sendControl({ type: 'audio_control', volume: state.robotVolume });
  scheduleRender();
}

// --------------------------------------------------------------------------
// Focus/hidden deadman and joystick
// --------------------------------------------------------------------------

function updateVisibility() {
  const visible = document.visibilityState !== 'hidden';
  const wasVisible = state.visible;
  state.visible = visible;
  if (!visible && wasVisible) {
    input?.reset();
    triggerSafetyStop('page_hidden');
  }
}

function updateFocus(focused) {
  const wasFocused = state.focused;
  state.focused = focused;
  if (!focused && wasFocused) {
    input?.reset();
    triggerSafetyStop('page_blurred');
  }
  scheduleRender();
}

function bindJoystick() {
  const base = el['joystick-base'];
  const handle = el['joystick-handle'];
  if (!base || !handle) return;
  let pointerId = null;
  const update = (event) => {
    const rect = base.getBoundingClientRect();
    const centerX = rect.left + rect.width / 2;
    const centerY = rect.top + rect.height / 2;
    const radius = Math.max(1, Math.min(rect.width, rect.height) / 2);
    let dx = event.clientX - centerX;
    let dy = event.clientY - centerY;
    const distance = Math.hypot(dx, dy);
    if (distance > radius) {
      dx = dx / distance * radius;
      dy = dy / distance * radius;
    }
    const x = dx / radius;
    const y = -dy / radius;
    handle.style.transform =
      `translate(calc(-50% + ${x * 50}%), calc(-50% + ${-y * 50}%))`;
    input?.setJoystick(x, y);
    scheduleRender();
  };
  const stop = () => {
    pointerId = null;
    handle.style.transform = 'translate(-50%, -50%)';
    input?.setJoystick(0, 0);
    scheduleRender();
  };
  base.addEventListener('pointerdown', (event) => {
    if (!state.caps?.canSendMotion) return;
    pointerId = event.pointerId;
    try { base.setPointerCapture(pointerId); } catch (error) { /* optional */ }
    update(event);
  });
  base.addEventListener('pointermove', (event) => {
    if (pointerId === null || event.pointerId !== pointerId) return;
    update(event);
  });
  base.addEventListener('pointerup', (event) => {
    if (pointerId === null || event.pointerId !== pointerId) return;
    stop();
  });
  base.addEventListener('pointercancel', stop);
  base.addEventListener('lostpointercapture', stop);
}

// --------------------------------------------------------------------------
// Admin session/pairing management (REST, admin role only)
// --------------------------------------------------------------------------

function stopAdminPolling() {
  if (adminPollTimer !== null) {
    clearInterval(adminPollTimer);
    adminPollTimer = null;
  }
}

function ensureAdminPolling() {
  if (state.role !== 'admin' || !state.token) {
    stopAdminPolling();
    return;
  }
  if (adminPollTimer === null) {
    loadAdminData().catch((error) => appendLog(`管理面板加载失败: ${safeError(error)}`));
    adminPollTimer = setInterval(() => {
      if (state.role === 'admin' && document.visibilityState !== 'hidden') {
        loadAdminData().catch(() => {});
      }
    }, 5000);
  }
}

async function fetchAdmin(path, options = {}) {
  const url = `${path}${path.includes('?') ? '&' : '?'}token=${encodeURIComponent(state.token)}`;
  const response = await fetch(url, options);
  let payload = null;
  try { payload = await response.json(); } catch (error) { payload = null; }
  if (!response.ok) {
    const code = payload?.error || `http_${response.status}`;
    throw makeControlError(code, code);
  }
  return payload;
}

async function loadAdminData() {
  if (state.role !== 'admin' || !state.token) return;
  try {
    const [sessionsPayload, codesPayload] = await Promise.all([
      fetchAdmin('/api/admin/sessions'),
      fetchAdmin('/api/admin/pairing-codes'),
    ]);
    renderAdminSessions(sessionsPayload?.sessions || []);
    renderAdminCodes(codesPayload?.codes || []);
    setText('admin-status', `会话 ${sessionsPayload?.sessions?.length || 0} 个 · 待配对码 ${codesPayload?.codes?.length || 0} 个`);
  } catch (error) {
    setText('admin-status', `管理数据不可用: ${describeReason(error.code || error.message)}`);
  }
}

function renderAdminSessions(sessions) {
  const container = el['admin-sessions'];
  if (!container) return;
  container.textContent = '';
  if (sessions.length === 0) {
    const empty = document.createElement('div');
    empty.className = 'muted';
    empty.textContent = '没有活动浏览器会话';
    container.appendChild(empty);
    return;
  }
  for (const session of sessions) {
    const row = document.createElement('div');
    row.className = 'admin-row';
    const label = document.createElement('span');
    label.className = 'mono small';
    const shortId = session.kind === 'device'
      ? `${session.endpoint}:${session.device_id || ''}`
      : String(session.session_id || '').slice(0, 8);
    label.textContent = `${shortId} · ${session.kind}` +
      (session.session_id === state.sessionId ? ' (本会话)' : '');
    row.appendChild(label);
    if (session.kind === 'browser') {
      const select = document.createElement('select');
      for (const role of ['viewer', 'operator', 'admin']) {
        const option = document.createElement('option');
        option.value = role;
        option.textContent = role;
        if (role === session.role) option.selected = true;
        select.appendChild(option);
      }
      const apply = document.createElement('button');
      apply.type = 'button';
      apply.textContent = '改角色';
      apply.className = 'mini';
      apply.addEventListener('click', () => {
        changeSessionRole(session.session_id, select.value);
      });
      const kick = document.createElement('button');
      kick.type = 'button';
      kick.textContent = '踢出';
      kick.className = 'mini danger';
      kick.disabled = session.session_id === state.sessionId;
      kick.title = session.session_id === state.sessionId ? '不能踢出本会话' : '立即撤销会话';
      kick.addEventListener('click', () => {
        kickSession(session.session_id);
      });
      row.appendChild(select);
      row.appendChild(apply);
      row.appendChild(kick);
    }
    container.appendChild(row);
  }
}

function renderAdminCodes(codes) {
  const container = el['admin-codes'];
  if (!container) return;
  container.textContent = '';
  if (codes.length === 0) {
    const empty = document.createElement('div');
    empty.className = 'muted';
    empty.textContent = '没有未使用的配对码';
    container.appendChild(empty);
    return;
  }
  for (const code of codes) {
    const row = document.createElement('div');
    row.className = 'admin-row';
    const label = document.createElement('span');
    label.className = 'mono small';
    label.textContent = `${code.code} · ${code.role} · 至 ${new Date(code.expires_at).toLocaleTimeString('zh-CN', { hour12: false })}`;
    const revoke = document.createElement('button');
    revoke.type = 'button';
    revoke.textContent = '吊销';
    revoke.className = 'mini danger';
    revoke.addEventListener('click', () => revokePairingCode(code.code));
    row.appendChild(label);
    row.appendChild(revoke);
    container.appendChild(row);
  }
}

async function changeSessionRole(sessionId, role) {
  try {
    await fetchAdmin(`/api/admin/sessions/${encodeURIComponent(sessionId)}/role`, {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ role }),
    });
    appendLog(`已修改会话角色: ${role}`);
    await loadAdminData();
  } catch (error) {
    setText('admin-status', `改角色失败: ${describeReason(error.code || error.message)}`);
  }
}

async function kickSession(sessionId) {
  try {
    await fetchAdmin(`/api/admin/sessions/${encodeURIComponent(sessionId)}/kick`, {
      method: 'POST',
    });
    appendLog('已踢出会话');
    await loadAdminData();
  } catch (error) {
    setText('admin-status', `踢出失败: ${describeReason(error.code || error.message)}`);
  }
}

async function createPairingCode(role) {
  try {
    const payload = await fetchAdmin('/api/admin/pairing-codes', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ role }),
    });
    appendLog(`已生成 ${payload?.role || role} 配对码: ${payload?.code || ''}`);
    await loadAdminData();
  } catch (error) {
    setText('admin-status', `生成配对码失败: ${describeReason(error.code || error.message)}`);
  }
}

async function revokePairingCode(code) {
  try {
    await fetchAdmin('/api/admin/pairing-codes/revoke', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ code }),
    });
    appendLog('已吊销配对码');
    await loadAdminData();
  } catch (error) {
    setText('admin-status', `吊销失败: ${describeReason(error.code || error.message)}`);
  }
}

// --------------------------------------------------------------------------
// Rendering
// --------------------------------------------------------------------------

function roleAllowsButton(roles, role) {
  return roles.includes(role);
}

function renderLatencyPanel() {
  const view = buildLatencyPanel({
    mediaStats: state.av.mediaStats,
    telemetry: state.telemetry,
    localE2e: state.av.e2eStats,
    clock: state.av.clock,
  });
  setText('latency-e2e', view.e2e.text);
  const e2eNode = el['latency-e2e'];
  if (e2eNode) {
    e2eNode.className = `mono latency-value latency-${view.e2e.level}`;
  }
  setText('latency-e2e-detail',
    `颜色提示: ${view.e2e.levelLabel} | ${view.clock.text}` +
    ` | 滑动窗口 ${view.window_ms} ms`);
  setText('latency-video-stages',
    view.videoStages.map((row) => row.text).join('\n'));
  setText('latency-ai-stages',
    [view.ai.text, ...view.ai.stages.map((row) => row.text)].join('\n'));
  setText('latency-audio',
    [...view.audio.stages.map((row) => row.text), view.audio.browser.text]
      .join('\n'));
  setText('latency-control', view.control.text);
  setText('latency-frames', view.frames.text);
}

function render(overlayArg = null) {
  if (!el.console) return;
  const caps = computeCapabilities();
  state.caps = caps;
  const role = state.role;
  setText('robot-id', state.robotId || '—');
  const roleBadge = el['role-badge'];
  if (roleBadge) {
    roleBadge.textContent = ROLE_LABELS[role] || role;
    roleBadge.className = `badge role-${role}`;
  }
  setText('signaling-badge', `信令: ${state.signalingState}`);
  setText('av-badge', `AV: ${state.av.pcState}${state.av.videoTrack ? ' · 视频' : ''}${state.av.audioTrack ? ' · 音频' : ''}`);
  setText('data-badge', `Data: ${state.data.pcState}${state.data.authenticated ? ' · 已认证' : ''}`);
  const avBadge = el['av-badge'];
  if (avBadge) avBadge.className = `badge ${state.av.pcState === 'connected' ? 'ok' : 'warn'}`;
  const dataBadge = el['data-badge'];
  if (dataBadge) dataBadge.className = `badge ${state.data.pcState === 'connected' && state.data.authenticated ? 'ok' : 'warn'}`;

  const banner = describeEStopBanner({ state: state.control, ownsControl: caps.ownsControl });
  const bannerNode = el['estop-banner'];
  if (bannerNode) {
    bannerNode.textContent = banner.text;
    bannerNode.className = `banner ${banner.tone}`;
  }
  const viewTelemetry = withSampledHealth(state.telemetry, state.lastHealth);
  const degraded = describeDegraded({ telemetry: viewTelemetry });
  const degradeEntries = degradationEntries(viewTelemetry);
  if (state.role !== 'none' &&
    (state.data.pcState !== 'connected' || !state.data.authenticated)) {
    degradeEntries.push({
      reason: 'data_offline', code: 'data_offline', service: 'data',
      since_ts: 0, since_text: '—', last_error: 'Data 通道未连接或未认证',
      recovery_action: '等待 Data 重连与认证', manual_hold: false,
    });
  }
  setText('degradation-list', degradeEntries.length === 0 ? '无降级' :
    degradeEntries.map((entry) => {
      const parts = [`${entry.service ? `${entry.service}=` : ''}${entry.reason}`];
      if (entry.since_text && entry.since_text !== '—') parts.push(`自 ${entry.since_text}`);
      if (entry.last_error) parts.push(entry.last_error);
      if (entry.manual_hold) parts.push('手动保持');
      if (entry.recovery_action) parts.push(`恢复: ${entry.recovery_action}`);
      return parts.join(' | ');
    }).join('\n'));
  const mediaActionBlocked = !caps.canMediaAction || Boolean(state.busyAction);
  setDisabled('degrade-hold-btn', mediaActionBlocked || degradeEntries.length === 0,
    caps.canMediaAction ? (Boolean(state.busyAction) ? '请求中…' : '当前无降级') : caps.mediaActionReason);
  setDisabled('degrade-retry-btn', mediaActionBlocked || degradeEntries.length === 0,
    caps.canMediaAction ? (Boolean(state.busyAction) ? '请求中…' : '当前无降级') : caps.mediaActionReason);
  setDisabled('degrade-auto-btn', mediaActionBlocked,
    caps.canMediaAction ? (Boolean(state.busyAction) ? '请求中…' : '') : caps.mediaActionReason);
  setText('degradation-reason', mediaActionStatus ||
    (caps.canMediaAction ? '' : caps.mediaActionReason));
  const degradedNode = el['degraded-banner'];
  if (degradedNode) {
    degradedNode.hidden = !degraded.degraded;
    degradedNode.textContent = degraded.degraded ? degraded.text : '';
  }

  for (const node of document.querySelectorAll('[data-roles]')) {
    const allowed = roleAllowsButton(String(node.dataset.roles).split(/\s+/), role);
    node.hidden = !allowed;
  }
  const viewerNote = el['viewer-readonly-note'];
  if (viewerNote) viewerNote.hidden = caps.canControl;

  // Status panel
  setText('status-authority', authorityLabel(state.control.authority_mode));
  setText('status-role', ROLE_LABELS[role] || role);
  setText('status-estop', state.control.estop_latched ? '锁存' : '已解除');
  setText('status-armed', state.control.motion_armed ? '已武装' : '未武装');
  const leaseMs = state.telemetry?.vehicle?.lease_remaining_ms ??
    state.control.lease_remaining_ms;
  setText('status-lease', `${formatNumber(leaseMs, 0)} ms / ${formatNumber(state.control.lease_ms, 0)} ms`);
  setText('status-signaling', state.signalingState);
  setText('status-endpoints', `AV ${state.endpoints.av ? '在线' : '离线'} / Data ${state.endpoints.data ? '在线' : '离线'}`);
  setText('status-channels',
    `control=${state.data.channels.control} motion=${state.data.channels.motion} ` +
    `telemetry-state=${state.data.channels['telemetry-state']} telemetry-map=${state.data.channels['telemetry-map']}`);
  setText('status-reject', state.control.last_reject_reason || '—');
  setText('status-transition', state.control.last_transition_reason || '—');

  const panels = telemetryPanels(viewTelemetry);
  setText('status-pose', panels.pose);
  setText('status-speed', panels.speed);
  setText('status-battery', panels.battery);
  setText('status-latency', panels.latency);
  setText('status-health', panels.health);
  setText('status-services', panels.services);
  setText('status-network', panels.network);
  setText('status-audio', panels.audio);
  setText('status-telemetry', panels.telemetry);
  setText('status-degraded', panels.degraded ? '降级' : '正常');
  setText('status-nav', panels.nav);
  setText('nav-state', panels.navState);
  setText('nav-goal', panels.navGoal);
  setText('nav-route', panels.navRoute);
  setText('global-map-meta', mapMetaText(state.maps.global, '全局地图'));
  setText('local-map-meta', mapMetaText(state.maps.local, '局部代价地图'));
  const overlay = overlayArg || refreshPerceptionOverlay();
  state.perception.overlay = overlay;
  setText('perception-status', perceptionStatusText({
    message: state.perception.message,
    overlay,
    channelOpen: state.perception.channelOpen,
  }));
  setText('perception-summary',
    `消息 ${state.perception.acceptedCount} · 过旧 ${state.perception.rejected}` +
    ` · 解析错误 ${state.perception.parseErrors}` +
    ` · 地图分块 过旧 ${state.maps.stale}/拒绝 ${state.maps.rejected}` +
    ` · 解码错误 ${state.maps.decodeErrors}` +
    (state.perception.lastError ? ` · 最近错误 ${state.perception.lastError}` : ''));
  const objectLines = perceptionObjectLines({ message: state.perception.message, overlay });
  setText('perception-list', objectLines.join('\n'));
  const overlaySelect = el['overlay-mode'];
  if (overlaySelect && overlaySelect.value !== state.perception.mode) {
    overlaySelect.value = state.perception.mode;
  }

  // Direct motion panel
  const busy = Boolean(state.busyAction);
  const motionReason = busy
    ? `请求中: ${state.busyAction}…`
    : caps.canSendMotion
      ? (state.manualStop || state.deadmanTripped
        ? '安全停止已触发，需恢复'
        : '直接运动控制可用（REMOTE）')
      : caps.motionReason;
  setText('motion-reason', motionReason);
  setDisabled('takeover-btn', busy || !caps.canTakeover,
    busy ? motionReason : caps.takeoverReason);
  setDisabled('release-btn', busy || !caps.canRelease,
    busy ? motionReason : caps.releaseReason);
  setDisabled('recover-auto-btn', busy || !caps.canRecover,
    busy ? motionReason : caps.recoverReason);
  setDisabled('recover-remote-btn', busy || !caps.canRecover,
    busy ? motionReason : caps.recoverReason);
  setDisabled('rearm-btn', busy || !caps.canRearm,
    busy ? motionReason : caps.rearmReason);
  setDisabled('force-release-btn', busy || !caps.canForceRelease,
    busy ? motionReason : caps.forceReleaseReason);
  setDisabled('estop-btn', !caps.canEstop, caps.estopReason);
  const stopAvailable = caps.canControl && state.data.authenticated &&
    state.data.channels.motion === 'open';
  setDisabled('stop-btn', !stopAvailable,
    stopAvailable ? '' : '控制通道未就绪');
  const sample = input ? input.sample() : null;
  if (sample) {
    setText('motion-values',
      `linear ${formatNumber(sample.linear, 2)} steering ${formatNumber(sample.steering, 2)}`);
  }

  // Audio controls and status
  setDisabled('ptt-btn', !caps.canAudioControl, caps.audioReason);
  setDisabled('full-duplex', !caps.canAudioControl, caps.audioReason);
  setDisabled('mic-mute-btn', !caps.canAudioControl, caps.audioReason);
  setDisabled('speaker-mute-btn', !caps.canAudioControl, caps.audioReason);
  setDisabled('robot-volume', !caps.canAudioControl, caps.audioReason);
  const fullDuplex = el['full-duplex'];
  if (fullDuplex) fullDuplex.checked = state.fullDuplex;
  const micMute = el['mic-mute-btn'];
  if (micMute) micMute.textContent = state.micMuted ? '机器人麦克风: 静音' : '机器人麦克风: 开启';
  const speakerMute = el['speaker-mute-btn'];
  if (speakerMute) speakerMute.textContent = state.speakerMuted ? '机器人扬声器: 静音' : '机器人扬声器: 开启';
  const volumeSlider = el['robot-volume'];
  if (volumeSlider && document.activeElement !== volumeSlider) {
    volumeSlider.value = String(state.robotVolume);
  }
  setText('robot-volume-value', `${Math.round(state.robotVolume * 100)}%`);
  const ptt = el['ptt-btn'];
  if (ptt) ptt.className = state.pttActive ? 'ptt active' : 'ptt';
  setText('audio-reason', caps.canAudioControl ? '语音上行可用（PTT/全双工）' : caps.audioReason);
  const audioMedia = state.av.audio;
  if (audioMedia) {
    setText('audio-state',
      `enabled=${audioMedia.enabled} degraded=${audioMedia.degraded} ptt_mode=${audioMedia.ptt_mode}` +
      ` ptt_active=${audioMedia.ptt_active} mic_muted=${audioMedia.mic_muted}` +
      ` speaker_muted=${audioMedia.speaker_muted} volume=${formatNumber(audioMedia.volume, 2)}`);
  } else {
    setText('audio-state', '等待媒体状态…');
  }

  // Target/cruise section is deliberately separate from direct motion control.
  // Draft points are map-frame; sending/canceling uses the ticket 15 control
  // protocol (`nav_goal_request`/`nav_cancel_request`) on the reliable channel.
  const navGating = navActionGating();
  let navHint;
  if (state.nav.busy) {
    navHint = `请求中: ${state.nav.busy === 'goal' ? '发送目标点/巡航' : '取消导航'}…`;
  } else if (!caps.canNavCommand) {
    navHint = caps.navReason;
  } else if (state.nav.draft.length === 0) {
    navHint = '先在地图上添加目标点（全局地图或局部代价地图点选）';
  } else if (state.nav.draft.length === 1) {
    navHint = '可发送目标点（1 点）；继续添加第 2 个点后可发送巡航';
  } else if (state.nav.draft.length <= NAV_MAX_WAYPOINTS) {
    navHint = `可发送巡航（${state.nav.draft.length} 点）`;
  } else {
    navHint = `目标点数量超过 ${NAV_MAX_WAYPOINTS} 个上限`;
  }
  setText('nav-reason', navHint);
  setText('nav-current-waypoint', panels.navCurrent);
  setText('nav-failure',
    describeNavFailure({ telemetry: state.telemetry, lastResult: state.nav.lastResult }) || '—');
  setText('nav-result', describeNavResult(state.nav.lastResult));
  setDisabled('nav-send-goal-btn', !navGating.canSendGoal, navGating.sendGoalReason);
  setDisabled('nav-send-cruise-btn', !navGating.canSendCruise, navGating.sendCruiseReason);
  setDisabled('nav-cancel-btn', !navGating.canCancel, navGating.cancelReason);
  setDisabled('nav-clear-draft-btn',
    !navGating.canEdit || state.nav.draft.length === 0,
    !navGating.canEdit ? navGating.editReason :
      (state.nav.draft.length === 0 ? '草稿为空' : ''));
  setText('nav-cancel-reason', navGating.canCancel ? '' : navGating.cancelReason);
  let navEditHint;
  if (!navGating.canEdit) navEditHint = navGating.editReason;
  else if (state.maps.local && !state.maps.local.mapToOdom?.valid) {
    navEditHint = '局部代价地图缺少有效 map_to_odom，点击局部地图不可用（仍可点击全局地图）';
  } else {
    navEditHint = '点击全局地图或局部代价地图添加目标点/巡航点；局部代价地图经 map_to_odom 换算到 map';
  }
  setText('nav-edit-reason', navEditHint);
  setText('nav-draft-summary', describeNavDraft(state.nav.draft));
  renderNavDraftList(navGating);

  // Media panel
  setText('media-state', mediaStateText(state.av.mediaState));
  setText('media-stats', mediaLatencyText(state.av.mediaStats));
  const clock = state.av.clock;
  setText('clock-info', clock.valid
    ? `offset ${formatNumber(clock.offset_ms, 2)} ± ${formatNumber(clock.uncertainty_ms, 2)} ms` +
      ` (min RTT ${formatNumber(clock.min_rtt_ms, 2)} ms, ${clock.samples} 样本)`
    : '时钟偏移未收敛');
  setText('e2e-info', state.av.e2eMs !== null
    ? `capture→display ${formatNumber(state.av.e2eMs, 2)} ms` +
      (state.av.matchedFrame?.meta?.frame_id !== undefined
        ? ` | frame #${state.av.matchedFrame.meta.frame_id}` : '')
    : '匹配采集帧后显示 e2e');
  renderLatencyPanel();
  setText('link-stats',
    `视频 ${formatNumber(state.av.linkStats.fps, 1)} fps · ` +
    `${formatBitrate(state.av.linkStats.bitrateBps)} · ` +
    `RTT ${formatNumber(state.av.linkStats.rttMs, 1)} ms · ` +
    `jitter ${formatNumber(state.av.linkStats.jitterMs, 1)} ms · ` +
    `loss ${formatNumber(state.av.linkStats.packetLoss * 100, 2)}% · ` +
    `decoded ${state.av.linkStats.framesDecoded} · dropped ${state.av.linkStats.framesDropped}`);

  // Remote audio local controls and unlock hint
  const audioElement = el['remote-audio'];
  if (audioElement) {
    audioElement.muted = Boolean(el['local-mute-btn']?.dataset.muted === 'true');
  }
  const unlock = el['audio-unlock-btn'];
  if (unlock) unlock.hidden = !state.av.audioPlayBlocked;
  const placeholder = el['video-placeholder'];
  if (placeholder) placeholder.hidden = state.av.videoTrack;

  // Admin polling only while admin.
  if (state.role !== 'admin') {
    stopAdminPolling();
  }
  ensureMotionLoop();
}

function drawOsd(overlayArg = null) {
  const canvas = el['video-osd'];
  const video = el['remote-video'];
  if (!canvas || !video) return;
  const rect = video.getBoundingClientRect();
  const width = Math.max(1, Math.round(rect.width || 640));
  const height = Math.max(1, Math.round(rect.height || Math.round(width * 9 / 16)));
  const dpr = Math.min(2, window.devicePixelRatio || 1);
  const pixelWidth = Math.round(width * dpr);
  const pixelHeight = Math.round(height * dpr);
  if (canvas.width !== pixelWidth || canvas.height !== pixelHeight) {
    canvas.width = pixelWidth;
    canvas.height = pixelHeight;
    canvas.style.width = `${width}px`;
    canvas.style.height = `${height}px`;
  }
  const context = canvas.getContext('2d');
  if (!context) return;
  context.setTransform(dpr, 0, 0, dpr, 0, 0);
  context.clearRect(0, 0, width, height);
  const overlay = overlayArg || refreshPerceptionOverlay();
  state.perception.overlay = overlay;
  drawPerceptionOverlay(context, width, height, state.perception.message, overlay);
  const frameTimes = state.av.frameTimes;
  let fps = state.av.linkStats.fps;
  if (frameTimes.length >= 2) {
    const span = frameTimes[frameTimes.length - 1] - frameTimes[0];
    if (span > 0) fps = (frameTimes.length - 1) * 1000 / span;
  }
  if (!fps) fps = Number(state.av.mediaState?.fps || 0);
  const linkStats = { ...state.av.linkStats, fps };
  const lines = formatOsdLines({
    role: state.role,
    state: state.control,
    mediaState: state.av.mediaState,
    mediaStats: state.av.mediaStats,
    linkStats,
    clock: state.av.clock,
    e2eMs: state.av.e2eMs,
    frameMeta: state.av.matchedFrame?.meta || state.av.lastFrameMeta,
    avState: state.av.pcState,
    dataState: state.data.pcState,
  });
  if (state.perception.message && overlay) {
    const shownAlignment = overlay.overlayAlignmentMs ??
      overlay.alignmentMs;
    const alignment = shownAlignment === null || shownAlignment === undefined
      ? '—' : `${formatNumber(shownAlignment, 1)} ms`;
    lines.push(`perception #${overlay.frameId} Δalign ${alignment} | ${overlay.mode}` +
      ` ${overlay.drawable ? 'draw' : (overlay.reason || '—')}`);
  }
  context.font = '12px ui-monospace, SFMono-Regular, Menlo, monospace';
  context.textBaseline = 'top';
  const lineHeight = 17;
  let maxWidth = 0;
  for (const line of lines) maxWidth = Math.max(maxWidth, context.measureText(line).width);
  const padding = 10;
  const boxWidth = Math.min(width - 12, Math.ceil(maxWidth) + padding * 2);
  const boxHeight = lines.length * lineHeight + padding * 1.4;
  context.fillStyle = 'rgba(4, 10, 16, 0.58)';
  context.fillRect(8, 8, boxWidth, boxHeight);
  context.strokeStyle = 'rgba(85, 214, 168, 0.35)';
  context.strokeRect(8.5, 8.5, boxWidth - 1, boxHeight - 1);
  context.fillStyle = '#e6eef5';
  lines.forEach((line, index) => {
    context.fillText(line, 8 + padding, 8 + padding * 0.7 + index * lineHeight);
  });
}

// --------------------------------------------------------------------------
// Event wiring and boot
// --------------------------------------------------------------------------

function readPairingCodeFromUrl(autoConnect) {
  const params = new URLSearchParams(window.location.search);
  const code = params.get('code');
  if (!code) return;
  if (el['pairing-code'] && !el['pairing-code'].value) {
    el['pairing-code'].value = code;
  }
  if (autoConnect && !loginAutoStarted && state.role === 'none' && !signaling?.isOpen) {
    loginAutoStarted = true;
    connectWithPairingCode(code);
  }
}

function bindEvents() {
  el['login-form']?.addEventListener('submit', (event) => {
    event.preventDefault();
    connectWithPairingCode(el['pairing-code']?.value || '');
  });
  el['takeover-btn']?.addEventListener('click', () => { requestTakeover(); });
  el['release-btn']?.addEventListener('click', () => { requestRelease(); });
  el['recover-auto-btn']?.addEventListener('click', () => { requestRecover('auto'); });
  el['recover-remote-btn']?.addEventListener('click', () => { requestRecover('remote'); });
  el['rearm-btn']?.addEventListener('click', () => { requestRearm(); });
  el['estop-btn']?.addEventListener('click', () => { requestEstop(); });
  el['stop-btn']?.addEventListener('click', () => { requestManualStop(); });
  el['force-release-btn']?.addEventListener('click', () => { requestForceRelease(); });
  el['degrade-hold-btn']?.addEventListener('click', () => { requestMediaAction('hold'); });
  el['degrade-retry-btn']?.addEventListener('click', () => { requestMediaAction('retry'); });
  el['degrade-auto-btn']?.addEventListener('click', () => { requestMediaAction('auto'); });
  el['keyframe-btn']?.addEventListener('click', () => {
    if (avLink?.sendControl({ type: 'keyframe_request' })) appendLog('已请求关键帧');
  });
  el['audio-unlock-btn']?.addEventListener('click', () => {
    const audio = el['remote-audio'];
    if (!audio) return;
    state.av.audioPlayBlocked = false;
    audio.play().then(() => scheduleRender()).catch((error) => {
      appendLog(`音频播放失败: ${safeError(error)}`);
    });
  });
  el['local-mute-btn']?.addEventListener('click', () => {
    const button = el['local-mute-btn'];
    const next = button.dataset.muted !== 'true';
    button.dataset.muted = next ? 'true' : 'false';
    button.textContent = next ? '本机声音: 静音' : '本机声音: 开启';
    if (el['remote-audio']) el['remote-audio'].muted = next;
  });
  el['local-volume']?.addEventListener('input', () => {
    const audio = el['remote-audio'];
    if (audio) audio.volume = clamp(Number(el['local-volume'].value) / 100, 0, 1);
  });
  el['ptt-btn']?.addEventListener('pointerdown', (event) => {
    event.preventDefault();
    startPtt();
  });
  el['ptt-btn']?.addEventListener('pointerup', () => stopPtt());
  el['ptt-btn']?.addEventListener('pointercancel', () => stopPtt());
  el['ptt-btn']?.addEventListener('pointerleave', () => stopPtt());
  el['ptt-btn']?.addEventListener('keydown', (event) => {
    if (event.code === 'Space' || event.code === 'Enter') {
      event.preventDefault();
      startPtt();
    }
  });
  el['ptt-btn']?.addEventListener('keyup', (event) => {
    if (event.code === 'Space' || event.code === 'Enter') {
      event.preventDefault();
      stopPtt();
    }
  });
  el['full-duplex']?.addEventListener('change', (event) => {
    applyFullDuplex(Boolean(event.target.checked));
  });
  el['mic-mute-btn']?.addEventListener('click', () => applyMicMuted(!state.micMuted));
  el['speaker-mute-btn']?.addEventListener('click', () => applySpeakerMuted(!state.speakerMuted));
  el['robot-volume']?.addEventListener('change', (event) => {
    applyRobotVolume(Number(event.target.value));
  });
  el['overlay-mode']?.addEventListener('change', (event) => {
    const value = event.target.value;
    if (isPerceptionMode(value)) {
      state.perception.mode = value;
      scheduleRender();
    }
  });
  el['global-map']?.addEventListener('click', (event) => {
    handleMapClick('global', event.currentTarget, event.clientX, event.clientY);
  });
  el['local-map']?.addEventListener('click', (event) => {
    handleMapClick('local', event.currentTarget, event.clientX, event.clientY);
  });
  el['nav-draft-list']?.addEventListener('click', (event) => {
    const button = event.target.closest?.('button[data-nav-action]');
    if (!button) return;
    handleNavDraftAction(button.dataset.navAction, Number(button.dataset.index));
  });
  el['nav-send-goal-btn']?.addEventListener('click', () => { requestNavGoal(); });
  el['nav-send-cruise-btn']?.addEventListener('click', () => { requestNavGoal(); });
  el['nav-cancel-btn']?.addEventListener('click', () => { requestNavCancel(); });
  el['nav-clear-draft-btn']?.addEventListener('click', () => { handleNavDraftAction('clear'); });
  el['create-operator-code']?.addEventListener('click', () => createPairingCode('operator'));
  el['create-viewer-code']?.addEventListener('click', () => createPairingCode('viewer'));
  el['admin-refresh']?.addEventListener('click', () => {
    loadAdminData().catch((error) => appendLog(`管理面板刷新失败: ${safeError(error)}`));
  });
  window.addEventListener('blur', () => updateFocus(false));
  window.addEventListener('focus', () => updateFocus(true));
  document.addEventListener('visibilitychange', updateVisibility);
  bindJoystick();
  window.addEventListener('error', (event) => {
    appendLog(`页面错误: ${event.message || safeError(event.error)}`);
  });
  window.addEventListener('unhandledrejection', (event) => {
    appendLog(`未处理拒绝: ${safeError(event.reason)}`);
  });
}

function boot() {
  cacheDom();
  bindEvents();
  state.visible = document.visibilityState !== 'hidden';
  state.focused = state.visible;
  input = new DirectMotionInput({
    target: window,
    isActive: () => Boolean(state.caps?.canSendMotion && !state.manualStop &&
      !state.deadmanTripped),
  });
  input.attach();
  signaling = new SignalingClient({
    url: defaultSignalingUrl(window.location),
    onReady: (message) => handleReady(message),
    onEndpointStatus: (statuses) => handleEndpointStatus(statuses),
    onRelay: (message) => handleRelay(message),
    onError: (message) => handleSignalingError(message),
    onClose: () => handleSignalingClose(),
    onStateChange: (status) => handleSignalingState(status),
  });
  fetch('/healthz')
    .then((response) => response.ok ? response.json() : Promise.reject(new Error(`http ${response.status}`)))
    .then((payload) => {
      setText('web-health', payload?.status === 'ok'
        ? `信令服务正常（robot ${payload.robot_id}）`
        : '信令服务异常');
    })
    .catch(() => setText('web-health', '信令服务不可达'));
  readPairingCodeFromUrl(true);
  osdTimer = setInterval(() => {
    const overlay = refreshPerceptionOverlay();
    drawOsd(overlay);
    drawMaps();
    render(overlay);
  }, 250);
  showLogin('');
  render();
  const params = new URLSearchParams(window.location.search);
  if (params.has('debug')) {
    window.__robotConsole = {
      snapshot: () => ({
        role: state.role,
        sessionId: state.sessionId,
        robotId: state.robotId,
        signalingState: state.signalingState,
        endpoints: { ...state.endpoints },
        av: {
          pcState: state.av.pcState,
          controlOpen: state.av.controlOpen,
          perceptionChannelOpen: state.av.perceptionChannelOpen,
          videoTrack: state.av.videoTrack,
          audioTrack: state.av.audioTrack,
          audio: state.av.audio,
          mediaState: state.av.mediaState,
          clock: state.av.clock,
          e2eMs: state.av.e2eMs,
          e2eStats: state.av.e2eStats,
          e2eWindowSize: state.av.e2eWindow.length,
          lastRtpTimestamp: state.av.lastRtpTimestamp,
          mediaStats: state.av.mediaStats,
          reportCount: state.av.reportCount,
          linkStats: state.av.linkStats,
        },
        maps: {
          global: state.maps.global ? {
            msgId: state.maps.global.msgId, version: state.maps.global.version,
            kind: state.maps.global.kind, frameId: state.maps.global.frameId,
            width: state.maps.global.width, height: state.maps.global.height,
            resolution: state.maps.global.resolution,
            originX: state.maps.global.originX, originY: state.maps.global.originY,
            encoding: state.maps.global.encoding,
            mapToOdom: { ...state.maps.global.mapToOdom },
            imageReady: Boolean(state.maps.globalImage),
          } : null,
          local: state.maps.local ? {
            msgId: state.maps.local.msgId, version: state.maps.local.version,
            kind: state.maps.local.kind, frameId: state.maps.local.frameId,
            width: state.maps.local.width, height: state.maps.local.height,
            resolution: state.maps.local.resolution,
            originX: state.maps.local.originX, originY: state.maps.local.originY,
            encoding: state.maps.local.encoding,
            mapToOdom: { ...state.maps.local.mapToOdom },
            imageReady: Boolean(state.maps.localImage),
          } : null,
          stats: {
            ...state.maps.assembler.stats,
            rejectedTotal: state.maps.rejected, staleTotal: state.maps.stale,
            decodeErrors: state.maps.decodeErrors,
          },
        },
        perception: {
          channelOpen: state.perception.channelOpen,
          mode: state.perception.mode,
          acceptedCount: state.perception.acceptedCount,
          rejected: state.perception.rejected,
          parseErrors: state.perception.parseErrors,
          lastError: state.perception.lastError,
          message: state.perception.message ? {
            frameId: state.perception.message.header.frameId,
            captureTsUs: state.perception.message.header.captureTsUs,
            publishTsUs: state.perception.message.header.publishTsUs,
            objectCount: state.perception.message.header.objectCount,
            maskCount: state.perception.message.header.maskCount,
            depthWidth: state.perception.message.depthWidth,
            depthHeight: state.perception.message.depthHeight,
            flags: { ...state.perception.message.flags },
            objects: state.perception.message.objects.map((object) => ({
              trackId: object.track_id, className: object.class_name,
              state: object.state, velState: object.vel_state,
              box2d: Array.isArray(object.box2d_capture) ? [...object.box2d_capture] : null,
              posMap: Array.isArray(object.pos_map_capture) ? [...object.pos_map_capture] : null,
              hasMask: Boolean(object.mask),
            })),
          } : null,
          overlay: state.perception.overlay ? {
            mode: state.perception.overlay.mode,
            drawable: state.perception.overlay.drawable,
            reason: state.perception.overlay.reason,
            matched: state.perception.overlay.matched,
            expired: state.perception.overlay.expired,
            ageMs: state.perception.overlay.ageMs,
            alignmentMs: state.perception.overlay.alignmentMs,
            overlayAlignmentMs: state.perception.overlay.overlayAlignmentMs,
            alignmentSource: state.perception.overlay.alignmentSource,
            drawMasks: state.perception.overlay.drawMasks,
            drawDepth: state.perception.overlay.drawDepth,
            objects: (state.perception.overlay.objects || []).map((entry) => ({
              trackId: entry.trackId, drawable: entry.drawable, reason: entry.reason,
              gate: entry.gate, box: entry.box, pixel: entry.pixel,
              residualPx: entry.residualPx,
            })),
          } : null,
        },
        data: {
          pcState: state.data.pcState,
          channels: { ...state.data.channels },
          authenticated: state.data.authenticated,
          authReason: state.data.authReason,
        },
        control: { ...state.control },
        nav: {
          draft: state.nav.draft.map((point) => ({ ...point })),
          busy: state.nav.busy,
          lastResult: state.nav.lastResult ? { ...state.nav.lastResult } : null,
        },
        controlTokenPresent: Boolean(state.controlToken),
        telemetry: state.telemetry,
        focused: state.focused,
        visible: state.visible,
        manualStop: state.manualStop,
        deadmanTripped: state.deadmanTripped,
        framesSent,
        framesSentRemote,
        motionSeq,
        logs: state.logs.slice(-30),
        caps: state.caps ? { ...state.caps } : null,
      }),
      request: (type, fields, options) => sendControlRequest(type, fields, options),
      rawRequest: (type, fields, options) => sendRawControl(type, fields, options),
      feedPerception: (bytes) => { handlePerceptionMessage(bytes); return true; },
      feedMapChunk: (bytes) => { handleMapChunk(bytes); return true; },
      feedAvControl: (message) => {
        handleAvControlMessage(message);
        return true;
      },
      feedTelemetryState: (message) => {
        handleTelemetryState(message);
        return true;
      },
      setDebugRole: (role) => {
        state.role = normalizeRole(role);
        if (state.role === 'none') {
          state.data.authenticated = false;
        } else {
          state.sessionId = state.sessionId || 'debug-session';
          state.data.authenticated = true;
          state.data.pcState = 'connected';
          state.data.channels = {
            ...state.data.channels,
            control: 'open', motion: 'open',
            'telemetry-state': 'open', 'telemetry-map': 'open',
          };
        }
        scheduleRender();
        return true;
      },
      rebuildData: () => {
        if (!dataLink) return false;
        dataLink.rebuild('debug');
        return true;
      },
      redraw: () => {
        const overlay = refreshPerceptionOverlay();
        drawOsd(overlay);
        drawMaps();
        render(overlay);
        return true;
      },
      feedFrameMeta: (meta) => {
        if (!meta || typeof meta !== 'object') return false;
        state.av.lastFrameMeta = meta;
        state.av.frameBuffer.push(meta);
        state.av.matchedFrame = {
          meta,
          expectedDisplayTime: performance.now(),
          presentationTime: performance.now(),
          receivedAt: performance.now(),
        };
        scheduleRender();
        return true;
      },
      setPerceptionMode: (mode) => {
        if (isPerceptionMode(mode)) {
          state.perception.mode = mode;
          scheduleRender();
          return true;
        }
        return false;
      },
    };
  }
}

if (document.readyState === 'loading') {
  document.addEventListener('DOMContentLoaded', boot);
} else {
  boot();
}
