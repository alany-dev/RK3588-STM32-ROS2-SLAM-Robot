// Pure view-model helpers for the Web latency panel (ticket 21).  The panel
// keeps four measurement meanings visibly separate:
//   video e2e      capture SOF -> rVFC expectedDisplayTime (clock-offset based)
//   video stages   robot pipeline segments from media_stats.video.stages_ms
//   AI branch      perception segments from media_stats.ai (never in video e2e)
//   audio/control  their own media_stats.audio / Data telemetry fields

import { formatNumber } from './console-model.js';

export const E2E_WARN_MS = 200;
export const E2E_DANGER_MS = 300;
export const LATENCY_WINDOW_MS = 5000;

export const VIDEO_STAGE_DEFINITIONS = [
  ['capture_to_eis', '采集→EIS'],
  ['eis_to_encode', 'EIS→编码提交'],
  ['encode', '编码'],
  ['encode_to_send', '编码→发送'],
  ['send_queue', '发送队列等待'],
  ['send', '发送'],
];

export const AI_STAGE_DEFINITIONS = [
  ['dispatch_wait', '调度等待'],
  ['seg_prepare', 'seg 预处理'],
  ['seg', 'seg 推理'],
  ['depth_prepare', 'depth 预处理'],
  ['depth', 'depth 推理'],
  ['join_wait', '同帧 join 等待'],
  ['postprocess', '后处理(解码)'],
  ['tracking', '跟踪'],
  ['fusion', '融合(平面/目标/速度)'],
  ['compensation', '位姿补偿'],
  ['publish', '序列化发布'],
  ['total', '总时延(SOF→发布)'],
];

export const AUDIO_STAGE_DEFINITIONS = [
  ['capture_to_encode', '采集→编码'],
  ['encode_to_send', '编码→发送'],
];

export function e2eSeverity(p95Ms) {
  const value = Number(p95Ms);
  if (!Number.isFinite(value) || value <= 0) return 'none';
  if (value > E2E_DANGER_MS) return 'danger';
  if (value > E2E_WARN_MS) return 'warn';
  return 'ok';
}

export function severityLabel(level) {
  switch (level) {
    case 'danger': return '红 (>300 ms)';
    case 'warn': return '黄 (>200 ms)';
    case 'ok': return '正常';
    default: return '等待数据';
  }
}

function finiteNumber(value) {
  const number = Number(value);
  return Number.isFinite(number) ? number : null;
}

export function normalizeStageSummary(summary) {
  if (!summary || typeof summary !== 'object') return null;
  const count = Number(summary.count);
  if (!Number.isFinite(count) || count <= 0) return null;
  return {
    count,
    last_ms: finiteNumber(summary.last_ms) ?? 0,
    mean_ms: finiteNumber(summary.mean_ms) ?? 0,
    p50_ms: finiteNumber(summary.p50_ms) ?? 0,
    p95_ms: finiteNumber(summary.p95_ms) ?? 0,
    p99_ms: finiteNumber(summary.p99_ms) ?? 0,
  };
}

export function formatStageSummary(summary, digits = 2) {
  const value = normalizeStageSummary(summary);
  if (!value) return '—';
  return `p50 ${formatNumber(value.p50_ms, digits)} / p95 ${formatNumber(value.p95_ms, digits)} / p99 ${formatNumber(value.p99_ms, digits)} ms (n=${value.count})`;
}

function stageRows(stages, definitions) {
  const source = stages && typeof stages === 'object' ? stages : {};
  return definitions.map(([key, label]) => {
    const summary = normalizeStageSummary(source[key]);
    return {
      key,
      label,
      summary,
      text: `${label}  ${formatStageSummary(summary)}`,
    };
  });
}

export function frameStageRows(frames) {
  if (!Array.isArray(frames)) return [];
  return frames.map((frame) => {
    if (!frame || typeof frame !== 'object') return null;
    const capture = finiteNumber(frame.cap ?? frame.capture_mono);
    const eis = finiteNumber(frame.eis ?? frame.eis_done);
    const encodeStart = finiteNumber(frame.e0 ?? frame.encode_start);
    const encodeDone = finiteNumber(frame.e1 ?? frame.encode_done);
    const send = finiteNumber(frame.s0 ?? frame.send_mono);
    const sendDone = finiteNumber(frame.s1 ?? frame.send_done);
    const delta = (later, earlier) => (
      later !== null && earlier !== null ? Math.max(0, later - earlier) : null
    );
    return {
      frame_id: Number(frame.id ?? frame.frame_id) || 0,
      rtp_ts: Number(frame.rtp ?? frame.rtp_ts) >>> 0,
      capture_mono_ms: capture,
      capture_to_eis_ms: delta(eis, capture),
      eis_to_encode_ms: delta(encodeStart, eis),
      encode_ms: delta(encodeDone, encodeStart),
      send_queue_ms: delta(send, encodeDone),
      send_ms: delta(sendDone, send),
      robot_total_ms: delta(sendDone, capture),
    };
  }).filter(Boolean);
}

export function formatRecentFrames(frames) {
  const rows = frameStageRows(frames);
  if (rows.length === 0) return '等待最近帧明细（media_stats.frames）…';
  const lines = ['#frame  rtp_ts      capture_ms     c→eis  eis→enc   enc  queue  send  total(ms)'];
  for (const row of rows) {
    const ms = (value) => (value === null ? '—' : formatNumber(value, 2));
    lines.push(
      `#${row.frame_id}  ${row.rtp_ts}  ${row.capture_mono_ms === null ? '—' : formatNumber(row.capture_mono_ms, 2)}` +
      `  ${ms(row.capture_to_eis_ms)}  ${ms(row.eis_to_encode_ms)}  ${ms(row.encode_ms)}` +
      `  ${ms(row.send_queue_ms)}  ${ms(row.send_ms)}  ${ms(row.robot_total_ms)}`);
  }
  return lines.join('\n');
}

export function buildLatencyPanel({
  mediaStats = null, telemetry = null, localE2e = null, clock = null,
} = {}) {
  const browserE2e = mediaStats?.browser_e2e || {};
  const serverE2e = normalizeStageSummary(browserE2e.e2e_ms);
  const local = normalizeStageSummary(localE2e);
  const e2eSummary = serverE2e && serverE2e.count > 0 ? serverE2e : local;
  const e2eValid = Boolean(e2eSummary && e2eSummary.count > 0);
  const e2eLevel = e2eValid ? e2eSeverity(e2eSummary.p95_ms) : 'none';
  const e2e = {
    valid: e2eValid,
    ...(e2eSummary || {
      count: 0, last_ms: 0, mean_ms: 0, p50_ms: 0, p95_ms: 0, p99_ms: 0,
    }),
    level: e2eLevel,
    levelLabel: severityLabel(e2eLevel),
    source: serverE2e && serverE2e.count > 0 ? 'media_stats' : (local ? 'local' : 'none'),
    text: e2eValid
      ? `e2e p50 ${formatNumber(e2eSummary.p50_ms, 2)} / p95 ${formatNumber(e2eSummary.p95_ms, 2)} / p99 ${formatNumber(e2eSummary.p99_ms, 2)} ms (n=${e2eSummary.count})`
      : '等待匹配帧与时钟偏移收敛…',
  };
  const clockSource = mediaStats?.clock?.valid ? mediaStats.clock : clock;
  const clockValid = Boolean(clockSource?.valid);
  const offset = finiteNumber(clockSource?.offset_ms);
  const uncertainty = finiteNumber(clockSource?.uncertainty_ms);
  const clockView = {
    valid: clockValid,
    offset_ms: offset ?? 0,
    uncertainty_ms: uncertainty ?? 0,
    samples: Number(clockSource?.samples) || 0,
    text: clockValid
      ? `offset ${formatNumber(offset, 2)} ± ${formatNumber(uncertainty, 2)} ms (n=${Number(clockSource?.samples) || 0})`
      : '时钟偏移未收敛',
  };
  const videoStages = stageRows(mediaStats?.video?.stages_ms, VIDEO_STAGE_DEFINITIONS);
  const aiRaw = mediaStats?.ai || {};
  const ai = {
    available: Boolean(aiRaw.available),
    frames: Number(aiRaw.frames) || 0,
    frames_dropped_ttl: Number(aiRaw.frames_dropped_ttl) || 0,
    stages: stageRows(aiRaw.stages_ms, AI_STAGE_DEFINITIONS),
    text: aiRaw.available
      ? `frames ${Number(aiRaw.frames) || 0} | TTL 丢弃 ${Number(aiRaw.frames_dropped_ttl) || 0} | 独立分支，不计入视频 e2e`
      : 'AI 分支未启用或未上报（不计入视频 e2e）',
  };
  const audioRaw = mediaStats?.audio || {};
  const audioStages = stageRows(audioRaw.stages_ms, AUDIO_STAGE_DEFINITIONS);
  const audioBrowserRaw = audioRaw.browser_e2e || {};
  const audioBrowser = audioBrowserRaw.valid
    ? {
      valid: true,
      e2e_ms: finiteNumber(audioBrowserRaw.e2e_ms) ?? 0,
      jitter_buffer_ms: finiteNumber(audioBrowserRaw.jitter_buffer_ms) ?? 0,
      decode_ms: finiteNumber(audioBrowserRaw.decode_ms) ?? 0,
      playout_ms: finiteNumber(audioBrowserRaw.playout_ms) ?? 0,
      packets_received: Number(audioBrowserRaw.packets_received) || 0,
      packets_lost: Number(audioBrowserRaw.packets_lost) || 0,
      text: `浏览器音频 e2e ${formatNumber(audioBrowserRaw.e2e_ms, 1)} ms | jitter ${formatNumber(audioBrowserRaw.jitter_buffer_ms, 1)} ms | 丢包 ${Number(audioBrowserRaw.packets_lost) || 0}`,
    }
    : { valid: false, text: '浏览器音频 e2e 未上报' };
  const vehicle = telemetry?.vehicle || null;
  const controlP95 = finiteNumber(vehicle?.control_latency_p95_ms);
  const arbiterP95 = finiteNumber(vehicle?.arbiter_latency_p95_ms);
  const control = {
    valid: controlP95 !== null || arbiterP95 !== null,
    control_p95_ms: controlP95,
    arbiter_p95_ms: arbiterP95,
    text: telemetry
      ? `DataChannel→/cmd_vel_selected p95 ${formatNumber(controlP95, 2)} ms | arbiter p95 ${formatNumber(arbiterP95, 2)} ms（独立控制口径，不计入媒体 e2e）`
      : '等待 Data 遥测（控制口径独立，不计入媒体 e2e）',
  };
  const frames = Array.isArray(mediaStats?.frames) ? mediaStats.frames : [];
  return {
    hasMedia: Boolean(mediaStats),
    window_ms: Number(mediaStats?.window_ms) || LATENCY_WINDOW_MS,
    e2e,
    clock: clockView,
    videoStages,
    ai,
    audio: { stages: audioStages, browser: audioBrowser },
    control,
    frames: {
      rows: frameStageRows(frames),
      text: formatRecentFrames(frames),
    },
  };
}
