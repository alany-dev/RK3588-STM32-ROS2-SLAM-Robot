import { test } from 'node:test';
import assert from 'node:assert/strict';
import {
  describeDegraded, mapMetaText, mediaLatencyText, mediaStateText,
  perceptionObjectLines, perceptionStatusText, telemetryPanels,
  withSampledHealth,
} from './telemetry-view.js';

const TELEMETRY = {
  schema_version: 2, seq: 42, ts_mono_ms: 1000, ts_epoch_ms: 2000,
  session_role: 'operator',
  degraded_reason: [
    {
      reason: 'encode_sw_fallback', code: 'encode_sw_fallback', service: 'mpp',
      since_ts: 2000, last_error: 'MPP init failed',
      recovery_action: 'probe MPP primary', manual_hold: false,
    },
    {
      reason: 'audio_half_duplex', service: 'audio',
      since_ts: 1500, last_error: 'AEC unavailable',
      recovery_action: 'retry AEC', manual_hold: true,
    },
  ],
  pose: { frame_id: 'map', x: 1.5, y: -2.25, yaw_rad: 0.5, vx_mps: 0.2, wz_radps: -0.1 },
  nav: {
    state: 'navigating', goal_id: 'goal-1', source: 'web', goal_distance_m: 3.25,
    goal: { x: 4, y: 5, yaw: 1.2 },
    waypoints: [{ x: 4, y: 5, yaw: 1.2 }], current_index: 0,
    path: [{ x: 1, y: 1 }, { x: 2, y: 2 }, { x: 3, y: 3 }],
    footprint: [{ x: 0, y: 0 }], global_map_version: 5, local_map_version: 8,
  },
  vehicle: {
    speed_mps: 0.15, battery_percent: 87.5, voltage_v: 25.2, charging: false,
    steer_rad: -0.05, speed_limit_mps: 0.2, steer_limit_rad: 0.436,
    local_override_active: false, diagnostics: { level: 0, summary: 'ok' },
    control_latency_p95_ms: 3.21, arbiter_latency_p95_ms: 0.19,
  },
  health: {
    cpu: { avg_percent: 35.5, per_core: [10, 20] },
    npu: { util_percent: 12, freq_mhz: 1000 },
    memory: { used_mb: 1024, total_mb: 7914 },
    temperature_c: [45.5, 47.0],
    network: { rx_bps: 1000, tx_bps: 2000, rtt_ms: 0 },
    services: {
      av: 'degraded', data: 'ok', rkaiq: 'ok', can0: 'ok',
      audio: 'degraded', encoder: 'degraded', npu: 'ok',
      capture: 'ok', isp: 'ok', rga: 'ok', eis: 'ok', mpp: 'degraded',
      rknn: 'ok', webrtc: 'ok',
    },
    uptime_s: 3600,
  },
  audio: { ptt_active: true, speaker_muted: false, mic_muted: true, volume: 0.4, degraded: true },
};

test('telemetry panels project pose, vehicle, health, services, network, audio and latency', () => {
  const panels = telemetryPanels(TELEMETRY);
  assert.equal(panels.hasTelemetry, true);
  assert.equal(panels.degraded, true);
  assert.match(panels.pose, /帧 map \| x 1\.50 y -2\.25 yaw 0\.50 rad/);
  assert.match(panels.speed, /0\.15 m\/s \| 转向 -0\.05 rad \| 限速 0\.20 m\/s/);
  assert.match(panels.battery, /87\.5% 25\.2 V \| 诊断 ok/);
  assert.match(panels.health, /CPU 35\.5% NPU 12% 内存 1024\/7914 MB 温度 46\/47°C/);
  assert.match(panels.services, /av=degraded/);
  assert.match(panels.services, /audio=degraded/);
  assert.match(panels.services, /capture=ok/);
  assert.match(panels.services, /mpp=degraded/);
  assert.match(panels.services, /webrtc=ok/);
  assert.match(panels.network, /rx 1000 B\/s tx 2000 B\/s rtt 0\.0 ms/);
  assert.match(panels.audio, /ptt=on speaker_muted=no mic_muted=yes volume=0\.40 degraded=yes/);
  assert.match(panels.latency, /control p95 3\.21 ms \/ arbiter p95 0\.19 ms/);
  assert.match(panels.nav, /navigating \| goal goal-1 \| source web \| waypoints 1 \| index 0 \| path 3 点/);
  assert.equal(panels.navCurrent, '#1/1 (4.00, 5.00, yaw 1.20)');
  assert.match(panels.telemetry, /seq 42 \| schema 2 \| role operator \| 地图版本 g5\/l8 \| 降级: mpp=encode_sw_fallback/);
  assert.match(panels.telemetry, /audio=audio_half_duplex/);
  const empty = telemetryPanels(null);
  assert.equal(empty.hasTelemetry, false);
  assert.equal(empty.pose, '等待遥测…');
  assert.equal(empty.degraded, false);
  const noHealth = telemetryPanels({ ...TELEMETRY, health: undefined });
  assert.equal(noHealth.services, '等待 1 Hz health 快照…');
  assert.match(noHealth.health, /等待 1 Hz health 快照/);
});

test('withSampledHealth keeps the last 1 Hz health across 10 Hz ticks', () => {
  const tick = { ...TELEMETRY, health: undefined };
  assert.equal(withSampledHealth(tick, TELEMETRY.health).health, TELEMETRY.health);
  assert.equal(withSampledHealth(TELEMETRY, null).health, TELEMETRY.health);
  assert.equal(withSampledHealth(tick, null).health, undefined);
  assert.equal(withSampledHealth(null, TELEMETRY.health), null);
});

test('degraded state comes from degraded_reason or degraded/error services', () => {
  const described = describeDegraded({ telemetry: TELEMETRY });
  assert.equal(described.degraded, true);
  assert.match(described.text, /mpp=encode_sw_fallback/);
  assert.match(described.text, /MPP init failed/);
  assert.match(described.text, /手动保持/);
  assert.deepEqual(describeDegraded({ telemetry: { ...TELEMETRY, degraded_reason: 'av=degraded,audio=error' } }), {
    degraded: true, text: '降级: av=degraded,audio=error',
  });
  const noReason = { ...TELEMETRY, degraded_reason: [] };
  assert.equal(describeDegraded({ telemetry: noReason }).degraded, true);
  const healthy = { ...noReason, health: { ...TELEMETRY.health, services: { av: 'ok' } } };
  assert.deepEqual(describeDegraded({ telemetry: healthy }), { degraded: false, text: '' });
  assert.deepEqual(describeDegraded({ telemetry: null }), { degraded: false, text: '' });
});

test('map metadata text includes version, geometry, encoding and map_to_odom', () => {
  const global = { version: 3, width: 100, height: 50, resolution: 0.05, originX: -1, originY: -2, encoding: 'png', msgId: 4 };
  assert.equal(mapMetaText(global, '全局地图'),
    '全局地图 v3 · 100×50 @0.050 m/格 · origin (-1.00, -2.00) · png · msg 4');
  const local = {
    version: 2, width: 60, height: 60, resolution: 0.05, originX: -1.5, originY: -1.5,
    encoding: 'raw_u8', msgId: 9,
    mapToOdom: { x: 0.1, y: 0.2, yaw: 0.3, valid: true },
  };
  assert.match(mapMetaText(local, '局部代价地图'), /局部代价地图 v2 · 60×60/);
  assert.match(mapMetaText(local, '局部代价地图'), /map←odom \(0\.10, 0\.20, 0\.30 rad\)/);
  assert.equal(mapMetaText(null, '全局地图'), '等待全局地图快照…');
});

test('perception status and object lines reflect the scene model', () => {
  assert.match(perceptionStatusText({ channelOpen: false }), /通道未连接/);
  assert.equal(perceptionStatusText({ channelOpen: true }), '等待感知消息…');
  const message = {
    header: { frameId: 42, objectCount: 2, maskCount: 1 },
    flags: { depthValid: true, degraded: false },
    depthWidth: 192, depthHeight: 108, policy: { ttlMs: 300 },
    objects: [
      {
        track_id: 3, class_name: 'person', confidence: 0.9, state: 'active',
        box2d_capture: [10, 20, 30, 40], pos_map_capture: [1, 2, 0.5],
        speed_mps: 0.4, vel_state: 'valid', vel_age_ms: 20,
        pred_residual_sigma_m: 0.05, omit_reason: '',
      },
      {
        track_id: 4, class_name: 'car', confidence: 0.6, state: 'lost',
        box2d_capture: [0, 0, 0, 0], pos_map_capture: [3, 4, 0],
        speed_mps: 0, vel_state: 'none', vel_age_ms: 900,
        pred_residual_sigma_m: 0.2, omit_reason: 'lost',
      },
    ],
  };
  const overlay = {
    mode: 'matched', drawable: true, reason: '', ageMs: 40, alignmentMs: -12.5,
    objects: [
      { drawable: true, gate: 'solid' },
      { drawable: false, reason: 'lost' },
    ],
  };
  const status = perceptionStatusText({ message, overlay, channelOpen: true });
  assert.match(status, /帧 #42 \| 对象 2 \| 掩码 1 \| 深度 192×108 \| 正常 \| 结果年龄 40 ms/);
  assert.match(status, /Δalign -12\.5 ms/);
  assert.match(status, /模式 matched/);
  assert.match(status, /可绘制/);
  const lines = perceptionObjectLines({ message, overlay });
  assert.equal(lines.length, 2);
  assert.match(lines[0], /#3 person \| conf 0\.90 \| 状态 active \| box \[10,20,30,40\]/);
  assert.match(lines[0], /map \(1\.00, 2\.00, 0\.50\)/);
  assert.match(lines[0], /速度 0\.40 m\/s \(valid\)/);
  assert.match(lines[0], /gate=solid$/);
  assert.match(lines[1], /不画:lost/);
  assert.match(lines[1], /omit=lost/);
});

test('media state and latency text render ticket 12 fields', () => {
  assert.match(mediaStateText({
    encoder: 'mpp', width: 1536, height: 864, fps: 30, bitrate_bps: 4_000_000,
    quality_level: 0, viewers: 2, max_viewers: 4, encoding: true,
  }), /mpp 1536x864@30 4\.00 Mbps L0 viewers=2\/4 encoding=true/);
  const text = mediaLatencyText({
    window_ms: 5000,
    video: { stages_ms: { encode: { p95_ms: 12.5 }, send_queue: { p95_ms: 1.5 } } },
    browser_e2e: { total_playback_ms: 50, fps: 29.5, packet_loss_percent: 0.5, rtt_ms: 8 },
    ai: { available: true }, clock: { valid: true, offset_ms: 1200.5, uncertainty_ms: 4 },
  });
  assert.match(text, /window 5000 ms \| encode p95=12\.50ms send_queue p95=1\.50ms/);
  assert.match(text, /AI on/);
  assert.match(text, /browser totalPlayback 50\.00 ms fps 29\.5 loss 0\.50% rtt 8\.0 ms/);
  assert.match(text, /clock \+1200\.5±4\.0 ms/);
  assert.equal(mediaStateText(null), '等待 media_state…');
  assert.equal(mediaLatencyText(null), '等待 media_stats（1 Hz）…');
});
