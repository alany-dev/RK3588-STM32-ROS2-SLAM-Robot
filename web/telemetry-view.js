// Telemetry, health, latency and perception panel formatting.  Pure functions
// keep the panels a direct projection of `telemetry-state` / `av-perception`
// so a field mismatch is caught by unit tests instead of by eye.

import { formatBitrate, formatNumber } from './console-model.js';

// telemetry-state embeds health at 1 Hz while ticks arrive at 10 Hz.  Keep the
// last health snapshot so the health/services panels remain readable between
// health ticks (and on reconnect until the first health-bearing snapshot).
export function withSampledHealth(telemetry, lastHealth = null) {
  if (!telemetry) return null;
  if (telemetry.health) return telemetry;
  return lastHealth ? { ...telemetry, health: lastHealth } : telemetry;
}

export function describeDegraded({ telemetry = null } = {}) {
  const raw = telemetry?.degraded_reason;
  if (Array.isArray(raw)) {
    const entries = degradationEntries(telemetry);
    if (entries.length > 0) {
      return { degraded: true, text: `降级: ${entries.map(entryText).join(' ; ')}`, entries };
    }
  } else {
    const reason = typeof raw === 'string' ? raw.trim() : '';
    if (reason) return { degraded: true, text: `降级: ${reason}` };
  }
  const services = telemetry?.health?.services;
  if (services && typeof services === 'object') {
    const bad = Object.entries(services)
      .filter(([, value]) => value === 'degraded' || value === 'error')
      .map(([name, value]) => `${name}=${value}`);
    if (bad.length > 0) return { degraded: true, text: `降级: ${bad.join(', ')}` };
  }
  return { degraded: false, text: '' };
}

export function formatSinceTs(sinceTs) {
  const ms = Number(sinceTs);
  if (!Number.isFinite(ms) || ms <= 0) return '—';
  try {
    return new Date(ms).toISOString().replace('T', ' ').slice(0, 19);
  } catch {
    return '—';
  }
}

export function degradationEntries(telemetry) {
  const raw = telemetry?.degraded_reason;
  if (!Array.isArray(raw)) return [];
  return raw
    .filter((entry) => entry && typeof entry === 'object')
    .map((entry) => ({
      reason: String(entry.reason ?? entry.code ?? ''),
      code: String(entry.code ?? entry.reason ?? ''),
      service: String(entry.service ?? ''),
      since_ts: Number(entry.since_ts) || 0,
      since_text: formatSinceTs(entry.since_ts),
      last_error: String(entry.last_error ?? ''),
      recovery_action: String(entry.recovery_action ?? ''),
      manual_hold: Boolean(entry.manual_hold),
    }));
}

function entryText(entry) {
  const label = entry.service ? `${entry.service}=${entry.reason}` : entry.reason;
  const parts = [label];
  if (entry.since_text && entry.since_text !== '—') parts.push(`自 ${entry.since_text}`);
  if (entry.last_error) parts.push(entry.last_error);
  if (entry.manual_hold) parts.push('手动保持');
  if (entry.recovery_action) parts.push(`恢复: ${entry.recovery_action}`);
  return parts.join(' | ');
}

function servicesText(services) {
  if (!services || typeof services !== 'object') return '—';
  return [
    'av', 'data', 'rkaiq', 'can0', 'audio', 'encoder', 'npu',
    'capture', 'isp', 'rga', 'eis', 'mpp', 'rknn', 'webrtc',
  ]
    .map((name) => `${name}=${services[name] ?? '—'}`)
    .join(' ');
}

export function telemetryPanels(telemetry) {
  if (!telemetry) {
    return {
      hasTelemetry: false,
      pose: '等待遥测…',
      speed: '等待遥测…',
      battery: '等待遥测…',
      health: '等待遥测…',
      services: '等待遥测…',
      network: '等待遥测…',
      audio: '等待遥测…',
      latency: '等待遥测…',
      nav: '等待遥测…',
      navGoal: '—',
      navRoute: '—',
      navCurrent: '—',
      navState: '—',
      telemetry: '等待遥测…',
      degraded: false,
    };
  }
  const pose = telemetry.pose || {};
  const vehicle = telemetry.vehicle || {};
  const nav = telemetry.nav || {};
  const health = telemetry.health || null;
  const audio = telemetry.audio || {};
  const trajectory = Array.isArray(nav.path) ? nav.path : [];
  const waypoints = Array.isArray(nav.waypoints) ? nav.waypoints : [];
  const waypointIndex = Number(nav.current_index);
  let navCurrent = '—';
  if (waypoints.length > 0 && Number.isInteger(waypointIndex) &&
    waypointIndex >= 0 && waypointIndex < waypoints.length) {
    const waypoint = waypoints[waypointIndex] || {};
    navCurrent = `#${waypointIndex + 1}/${waypoints.length} ` +
      `(${formatNumber(waypoint.x, 2)}, ${formatNumber(waypoint.y, 2)},` +
      ` yaw ${formatNumber(waypoint.yaw, 2)})`;
  } else if (waypoints.length > 0) {
    navCurrent = `index ${nav.current_index ?? '—'} / ${waypoints.length}`;
  }
  const services = health?.services || {};
  const temperatures = Array.isArray(health?.temperature_c)
    ? health.temperature_c : [];
  const degraded = describeDegraded({ telemetry });
  return {
    hasTelemetry: true,
    pose: `帧 ${pose.frame_id || '—'} | x ${formatNumber(pose.x, 2)} y ${formatNumber(pose.y, 2)}` +
      ` yaw ${formatNumber(pose.yaw_rad, 2)} rad | v ${formatNumber(pose.vx_mps, 2)} m/s` +
      ` ω ${formatNumber(pose.wz_radps, 2)} rad/s`,
    speed: `${formatNumber(vehicle.speed_mps, 2)} m/s | 转向 ${formatNumber(vehicle.steer_rad, 2)} rad` +
      ` | 限速 ${formatNumber(vehicle.speed_limit_mps, 2)} m/s / ${formatNumber(vehicle.steer_limit_rad, 2)} rad` +
      `${vehicle.local_override_active ? ' | 本地覆盖' : ''}`,
    battery: `${formatNumber(vehicle.battery_percent, 1)}% ${formatNumber(vehicle.voltage_v, 1)} V` +
      `${vehicle.charging ? ' · 充电中' : ''} | 诊断 ${vehicle.diagnostics?.summary || '—'}`,
    health: health
      ? `CPU ${formatNumber(health.cpu?.avg_percent, 1)}% NPU ${formatNumber(health.npu?.util_percent, 0)}%` +
        ` 内存 ${formatNumber(health.memory?.used_mb, 0)}/${formatNumber(health.memory?.total_mb, 0)} MB` +
        ` 温度 ${temperatures.map((v) => formatNumber(v, 0)).join('/') || '—'}°C` +
        ` 运行 ${formatNumber(health.uptime_s, 0)} s`
      : '等待 1 Hz health 快照…',
    services: health ? servicesText(services) : '等待 1 Hz health 快照…',
    network: health
      ? `rx ${formatNumber(health.network?.rx_bps, 0)} B/s tx ${formatNumber(health.network?.tx_bps, 0)} B/s` +
        ` rtt ${formatNumber(health.network?.rtt_ms, 1)} ms`
      : '等待 1 Hz health 快照…',
    audio: `ptt=${audio.ptt_active ? 'on' : 'off'} speaker_muted=${audio.speaker_muted ? 'yes' : 'no'}` +
      ` mic_muted=${audio.mic_muted ? 'yes' : 'no'} volume=${formatNumber(audio.volume, 2)}` +
      ` degraded=${audio.degraded ? 'yes' : 'no'}`,
    latency: `control p95 ${formatNumber(vehicle.control_latency_p95_ms, 2)} ms /` +
      ` arbiter p95 ${formatNumber(vehicle.arbiter_latency_p95_ms, 2)} ms`,
    nav: `${nav.state || '—'} | goal ${nav.goal_id || '—'} | source ${nav.source || '—'}` +
      ` | waypoints ${waypoints.length} | index ${nav.current_index ?? '—'}` +
      ` | path ${trajectory.length} 点 | dist ${formatNumber(nav.goal_distance_m, 2)} m`,
    navGoal: `${nav.goal_id || '—'} | source ${nav.source || '—'} | goal ` +
      `(${formatNumber(nav.goal?.x, 2)}, ${formatNumber(nav.goal?.y, 2)}, ${formatNumber(nav.goal?.yaw, 2)})`,
    navRoute: `waypoints ${waypoints.length} | current_index ${nav.current_index ?? '—'} |` +
      ` distance ${formatNumber(nav.goal_distance_m, 2)} m`,
    navCurrent,
    navState: nav.state || '—',
    telemetry: `seq ${telemetry.seq ?? '—'} | schema ${telemetry.schema_version ?? '—'}` +
      ` | role ${telemetry.session_role || '—'}` +
      ` | 地图版本 g${nav.global_map_version ?? '—'}/l${nav.local_map_version ?? '—'}` +
      ` | ${degraded.degraded ? degraded.text : '无降级'}`,
    degraded: degraded.degraded,
  };
}

export function mapMetaText(snapshot, kindLabel = '地图') {
  if (!snapshot) return `等待${kindLabel}快照…`;
  const originX = Number(snapshot.originX) || 0;
  const originY = Number(snapshot.originY) || 0;
  const base = `${kindLabel} v${snapshot.version} · ${snapshot.width}×${snapshot.height}` +
    ` @${formatNumber(snapshot.resolution, 3)} m/格 · origin (${formatNumber(originX, 2)}, ${formatNumber(originY, 2)})` +
    ` · ${snapshot.encoding} · msg ${snapshot.msgId ?? '—'}`;
  const mapToOdom = snapshot.mapToOdom;
  if (mapToOdom && mapToOdom.valid) {
    return `${base} · map←odom (${formatNumber(mapToOdom.x, 2)}, ${formatNumber(mapToOdom.y, 2)},` +
      ` ${formatNumber(mapToOdom.yaw, 2)} rad)`;
  }
  return base;
}

function signedNumber(value, digits = 1) {
  const number = Number(value);
  if (!Number.isFinite(number)) return '—';
  return `${number >= 0 ? '+' : ''}${number.toFixed(digits)}`;
}

export function perceptionStatusText({ message, overlay, channelOpen = false } = {}) {
  if (!channelOpen && !message) return 'av-perception 通道未连接（等待 AV 节点发送端）';
  if (!message) return '等待感知消息…';
  const header = message.header;
  const flags = message.flags || {};
  const age = overlay && Number.isFinite(overlay.ageMs)
    ? ` | 结果年龄 ${formatNumber(overlay.ageMs, 0)} ms` +
      ` (TTL ${formatNumber(message.policy.ttlMs, 0)} ms)` : '';
  const align = overlay && overlay.alignmentMs !== null &&
    overlay.alignmentMs !== undefined
    ? ` | Δalign ${signedNumber(
      overlay.overlayAlignmentMs ?? overlay.alignmentMs, 1)} ms` : '';
  const mode = overlay?.mode ? ` | 模式 ${overlay.mode}` : '';
  const state = overlay ? (overlay.drawable ? '可绘制' : `不画: ${overlay.reason || '—'}`) : '';
  const degraded = overlay?.degraded
    ? ` | 降级 ${overlay.degradedReason || 'yes'}` + (overlay.fallback ? ` (${overlay.fallback})` : '')
    : '';
  const nearest = overlay?.nearestFrame
    ? ` | 最近邻帧 ±${formatNumber(overlay.frameMetaUncertaintyMs, 1)} ms`
    : '';
  return `帧 #${header.frameId} | 对象 ${header.objectCount} | 掩码 ${header.maskCount}` +
    ` | 深度 ${flags.depthValid ? `${message.depthWidth}×${message.depthHeight}` : '无效'}` +
    ` | ${flags.degraded ? '降级' : '正常'}${age}${align}${mode}${degraded}${nearest}${state ? ` | ${state}` : ''}`;
}

export function perceptionObjectLines({ message, overlay } = {}) {
  if (!message || !Array.isArray(message.objects)) return [];
  const decisions = Array.isArray(overlay?.objects) ? overlay.objects : [];
  return message.objects.map((object, index) => {
    const decision = decisions[index] || null;
    const box = Array.isArray(object.box2d_capture) && object.box2d_capture.length >= 4
      ? object.box2d_capture.map((value) => formatNumber(value, 0)).join(',') : '—';
    const pos = Array.isArray(object.pos_map_capture) ? object.pos_map_capture : [0, 0, 0];
    const parts = [
      `#${object.track_id} ${object.class_name || 'object'}`,
      `conf ${formatNumber(object.confidence, 2)}`,
      `状态 ${object.state || '—'}`,
      `box [${box}]`,
      `map (${formatNumber(pos[0], 2)}, ${formatNumber(pos[1], 2)}, ${formatNumber(pos[2], 2)})`,
      `速度 ${formatNumber(object.speed_mps, 2)} m/s (${object.vel_state || 'none'})`,
      `年龄 ${formatNumber(object.vel_age_ms, 0)} ms`,
      `位置σ ${formatNumber(object.pred_residual_sigma_m, 3)} m`,
    ];
    if (object.omit_reason) parts.push(`omit=${object.omit_reason}`);
    if (decision) {
      if (decision.drawable) {
        parts.push(decision.gate ? `gate=${decision.gate}` : '可画');
      } else {
        parts.push(`不画:${decision.reason || '—'}`);
      }
    }
    return parts.join(' | ');
  });
}

export function mediaLatencyText(mediaStats) {
  if (!mediaStats) return '等待 media_stats（1 Hz）…';
  const stages = mediaStats.video?.stages_ms || {};
  const stageText = Object.entries(stages)
    .map(([name, summary]) => `${name} p95=${formatNumber(summary?.p95_ms, 2)}ms`)
    .join(' ');
  const browserE2e = mediaStats.browser_e2e || {};
  const clock = mediaStats.clock || {};
  const e2e = browserE2e.e2e_ms;
  const e2eText = e2e && Number(e2e.count) > 0
    ? ` | e2e p50=${formatNumber(e2e.p50_ms, 2)} p95=${formatNumber(e2e.p95_ms, 2)}` +
      ` p99=${formatNumber(e2e.p99_ms, 2)} ms (n=${e2e.count})`
    : '';
  return `window ${mediaStats.window_ms} ms | ${stageText}` +
    ` | AI ${mediaStats.ai?.available ? 'on' : 'off'}` +
    ` | browser totalPlayback ${formatNumber(browserE2e.total_playback_ms, 2)} ms` +
    ` fps ${formatNumber(browserE2e.fps, 1)} loss ${formatNumber(browserE2e.packet_loss_percent, 2)}%` +
    ` rtt ${formatNumber(browserE2e.rtt_ms, 1)} ms${e2eText}` +
    ` | clock ${clock.valid ? `${signedNumber(clock.offset_ms, 1)}±${formatNumber(clock.uncertainty_ms, 1)} ms` : '—'}`;
}

export function mediaStateText(mediaState) {
  if (!mediaState) return '等待 media_state…';
  return `${mediaState.encoder || '—'} ${mediaState.width}x${mediaState.height}@${mediaState.fps}` +
    ` ${formatBitrate(mediaState.bitrate_bps)} L${mediaState.quality_level}` +
    ` viewers=${mediaState.viewers}/${mediaState.max_viewers}` +
    ` encoding=${mediaState.encoding}`;
}
