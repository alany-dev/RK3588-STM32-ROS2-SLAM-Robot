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
import { ClockOffsetFilter, audioCaptureMonoMsFromRtp, e2eMs } from './media-observation.js';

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
    e2eMs: null,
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
  telemetry: null,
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
  lastTelemetryRenderAt: 0,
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

const el = {};

const IDS = [
  'login', 'login-form', 'pairing-code', 'login-submit', 'login-status', 'web-health',
  'console', 'robot-id', 'role-badge', 'signaling-badge', 'av-badge', 'data-badge',
  'estop-banner', 'remote-video', 'video-osd', 'remote-audio', 'video-placeholder',
  'audio-unlock-btn', 'keyframe-btn', 'local-mute-btn', 'local-volume', 'link-stats',
  'status-authority', 'status-role', 'status-estop', 'status-armed', 'status-lease',
  'status-signaling', 'status-endpoints', 'status-channels', 'status-nav',
  'status-pose', 'status-speed', 'status-battery', 'status-latency', 'status-health',
  'status-reject', 'status-transition',
  'motion-reason', 'takeover-btn', 'release-btn', 'recover-auto-btn',
  'recover-remote-btn', 'rearm-btn', 'force-release-btn', 'estop-btn', 'stop-btn',
  'joystick-base', 'joystick-handle', 'motion-values', 'viewer-readonly-note',
  'ptt-btn', 'full-duplex', 'mic-mute-btn', 'speaker-mute-btn', 'robot-volume',
  'robot-volume-value', 'audio-reason', 'audio-state', 'audio-uplink',
  'nav-reason', 'nav-state', 'nav-goal', 'nav-route', 'nav-send-placeholder',
  'nav-cancel-placeholder', 'nav-note',
  'admin-panel', 'admin-status', 'admin-sessions', 'admin-codes',
  'create-operator-code', 'create-viewer-code', 'admin-refresh',
  'media-state', 'media-stats', 'clock-info', 'e2e-info', 'log-list',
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
  hideLoginAuto();
  if (el.login) el.login.hidden = false;
  if (el.console) el.console.hidden = true;
  setText('login-status', message);
  if (el['login-submit']) el['login-submit'].disabled = false;
}

function showConsole() {
  if (el.login) el.login.hidden = true;
  if (el.console) el.console.hidden = false;
}

function hideLoginAuto() {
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
  state.av.e2eMs = null;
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
  state.pending.clear();
  state.logs = [];
  renderLogs();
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
    if (state.role === 'viewer' || state.role === 'none') {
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
  });
}

function resetAvConnectionState() {
  stopAvReporting();
  videoGeneration += 1;
  state.av.controlOpen = false;
  state.av.videoTrack = false;
  state.av.audioTrack = false;
  state.av.e2eMs = null;
  state.av.matchedFrame = null;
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
  const cleanups = [];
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
  return cleanups;
}

function registerVideoFrame(video, generation) {
  if (!video || typeof video.requestVideoFrameCallback !== 'function') return;
  const callback = (now, metadata) => {
    if (generation !== videoGeneration) return;
    const times = state.av.frameTimes;
    times.push(now);
    while (times.length > 0 && now - times[0] > 1000) times.shift();
    if (metadata && metadata.rtpTimestamp !== undefined) {
      const frameMeta = state.av.frameBuffer.findByRtpTimestamp(metadata.rtpTimestamp, 10);
      if (frameMeta) {
        state.av.matchedFrame = {
          meta: frameMeta,
          expectedDisplayTime: Number(metadata.expectedDisplayTime),
          presentationTime: Number(metadata.presentationTime),
          receivedAt: now,
        };
        if (state.av.clock.valid) {
          const captureMs = Number(frameMeta.capture_ts_mono_ns) / 1e6;
          const expectedRobot = Number(metadata.expectedDisplayTime) +
            state.av.clock.offset_ms;
          if (Number.isFinite(captureMs) && Number.isFinite(expectedRobot)) {
            state.av.e2eMs = expectedRobot - captureMs;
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
  if (state.av.clock.valid) {
    payload.clockOffset = state.av.clock.offset_ms;
    payload.clockOffsetUncertainty = state.av.clock.uncertainty_ms;
    payload.clockOffsetSamples = state.av.clock.samples;
  }
  const audioReport = buildAudioE2e(audio, jitterBufferMs);
  if (audioReport) payload.audio = audioReport;
  link.sendControl(payload);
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
    onMapChunk: () => { /* ticket 17 will reassemble telemetry-map chunks */ },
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

function sendControlRequest(type, fields = {}, {
  timeoutMs = 2500,
  noAuthCheck = false,
  prefix = type,
} = {}) {
  if (!dataLink || !dataLink.controlOpen) {
    return Promise.reject(makeControlError('disconnected', '控制通道未连接'));
  }
  if (!noAuthCheck && !state.data.authenticated) {
    return Promise.reject(makeControlError('unauthorized', '控制通道未认证'));
  }
  if (type !== 'auth' && !roleAllows(state.role, type)) {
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
      const entry = state.pending.get(requestId);
      if (!entry) return;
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

// Acceptance/debug helper: sends a control request without the UI-side role
// filter so a test can prove the Data node rejects an out-of-role request.
// The server remains the security boundary; nothing is logged with tokens.
function sendRawControl(type, fields = {}, { timeoutMs = 2500 } = {}) {
  if (!dataLink || !dataLink.controlOpen) {
    return Promise.reject(makeControlError('disconnected', '控制通道未连接'));
  }
  const requestId = requestIdFor(++state.requestCounter, `raw-${type}`);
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
  scheduleRender();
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

function render() {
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

  const telemetry = state.telemetry;
  if (telemetry) {
    const pose = telemetry.pose || {};
    setText('status-pose',
      `x ${formatNumber(pose.x, 2)} y ${formatNumber(pose.y, 2)} yaw ${formatNumber(pose.yaw_rad, 2)} rad` +
      ` | v ${formatNumber(pose.vx_mps, 2)} m/s ω ${formatNumber(pose.wz_radps, 2)} rad/s`);
    const vehicle = telemetry.vehicle || {};
    setText('status-speed',
      `${formatNumber(vehicle.speed_mps, 2)} m/s | 转向 ${formatNumber(vehicle.steer_rad, 2)} rad` +
      ` | 限速 ${formatNumber(vehicle.speed_limit_mps, 2)} m/s`);
    setText('status-battery',
      `${formatNumber(vehicle.battery_percent, 1)}% ${formatNumber(vehicle.voltage_v, 1)} V` +
      `${vehicle.charging ? ' · 充电中' : ''} | ${vehicle.diagnostics?.summary || ''}`);
    setText('status-latency',
      `control p95 ${formatNumber(vehicle.control_latency_p95_ms, 2)} ms / ` +
      `arbiter p95 ${formatNumber(vehicle.arbiter_latency_p95_ms, 2)} ms`);
    const nav = telemetry.nav || {};
    setText('status-nav',
      `${nav.state || '—'} | goal ${nav.goal_id || '—'} | source ${nav.source || '—'}` +
      ` | waypoints ${(nav.waypoints || []).length} | index ${nav.current_index ?? '—'}` +
      ` | dist ${formatNumber(nav.goal_distance_m, 2)} m`);
    setText('nav-state', nav.state || '—');
    setText('nav-goal',
      `${nav.goal_id || '—'} | source ${nav.source || '—'} | goal ` +
      `(${formatNumber(nav.goal?.x, 2)}, ${formatNumber(nav.goal?.y, 2)}, ${formatNumber(nav.goal?.yaw, 2)})`);
    setText('nav-route',
      `waypoints ${(nav.waypoints || []).length} | current_index ${nav.current_index ?? '—'} | ` +
      `distance ${formatNumber(nav.goal_distance_m, 2)} m`);
    const health = telemetry.health;
    if (health) {
      const services = health.services || {};
      setText('status-health',
        `CPU ${formatNumber(health.cpu?.avg_percent, 1)}% NPU ${formatNumber(health.npu?.util_percent, 0)}%` +
        ` 内存 ${formatNumber(health.memory?.used_mb, 0)}/${formatNumber(health.memory?.total_mb, 0)} MB` +
        ` 温度 ${(health.temperature_c || []).map((v) => formatNumber(v, 0)).join('/') || '—'}°C` +
        ` | av=${services.av || '—'} data=${services.data || '—'} audio=${services.audio || '—'}`);
    } else {
      setText('status-health', '等待 1 Hz health 快照…');
    }
  } else {
    setText('status-pose', '等待遥测…');
    setText('status-speed', '等待遥测…');
    setText('status-battery', '等待遥测…');
    setText('status-latency', '等待遥测…');
    setText('status-nav', '等待遥测…');
    setText('status-health', '等待遥测…');
    setText('nav-state', '—');
    setText('nav-goal', '—');
    setText('nav-route', '—');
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

  // Target/cruise section is deliberately separate from direct motion: it
  // displays the Nav2 state and gating reason, while the map interaction is
  // delivered by tickets 17/18.
  setText('nav-reason', caps.canNavCommand
    ? 'Nav2 目标点/巡航点（AUTO）：地图选点交互由票 18 接入'
    : caps.navReason);
  setDisabled('nav-send-placeholder', true, '地图选点交互由票 18 接入');
  setDisabled('nav-cancel-placeholder', true, '取消交互由票 18 接入');

  // Media panel
  const media = state.av.mediaState;
  if (media) {
    setText('media-state',
      `${media.encoder || '—'} ${media.width}x${media.height}@${media.fps}` +
      ` ${formatBitrate(media.bitrate_bps)} L${media.quality_level}` +
      ` viewers=${media.viewers}/${media.max_viewers}` +
      ` encoding=${media.encoding}`);
  } else {
    setText('media-state', '等待 media_state…');
  }
  const stats = state.av.mediaStats;
  if (stats) {
    const stages = stats.video?.stages_ms || {};
    const stageText = Object.entries(stages)
      .map(([name, summary]) => `${name} p95=${formatNumber(summary?.p95_ms, 2)}ms`)
      .join(' ');
    const browserE2e = stats.browser_e2e || {};
    setText('media-stats',
      `window ${stats.window_ms} ms | ${stageText}` +
      ` | AI ${stats.ai?.available ? 'on' : 'off'}` +
      ` | browser totalPlayback ${formatNumber(browserE2e.total_playback_ms, 2)} ms` +
      ` fps ${formatNumber(browserE2e.fps, 1)} loss ${formatNumber(browserE2e.packet_loss_percent, 2)}%` +
      ` rtt ${formatNumber(browserE2e.rtt_ms, 1)} ms`);
  } else {
    setText('media-stats', '等待 media_stats（1 Hz）…');
  }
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

function drawOsd() {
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
    drawOsd();
    render();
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
          videoTrack: state.av.videoTrack,
          audioTrack: state.av.audioTrack,
          audio: state.av.audio,
          mediaState: state.av.mediaState,
          clock: state.av.clock,
          e2eMs: state.av.e2eMs,
          reportCount: state.av.reportCount,
          linkStats: state.av.linkStats,
        },
        data: {
          pcState: state.data.pcState,
          channels: { ...state.data.channels },
          authenticated: state.data.authenticated,
          authReason: state.data.authReason,
        },
        control: { ...state.control },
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
    };
  }
}

if (document.readyState === 'loading') {
  document.addEventListener('DOMContentLoaded', boot);
} else {
  boot();
}
