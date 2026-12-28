import { test } from 'node:test';
import assert from 'node:assert/strict';

import {
  buildLatencyPanel, e2eSeverity, formatRecentFrames, frameStageRows,
  severityLabel,
} from './latency-panel.js';

function summary(p50, p95, p99, count = 100) {
  return { count, last_ms: p50, mean_ms: p50, p50_ms: p50, p95_ms: p95, p99_ms: p99 };
}

test('e2e p95 color thresholds are yellow above 200 ms and red above 300 ms', () => {
  assert.equal(e2eSeverity(0), 'none');
  assert.equal(e2eSeverity(120), 'ok');
  assert.equal(e2eSeverity(200), 'ok');
  assert.equal(e2eSeverity(200.01), 'warn');
  assert.equal(e2eSeverity(300), 'warn');
  assert.equal(e2eSeverity(300.01), 'danger');
  assert.equal(e2eSeverity('bad'), 'none');
  assert.match(severityLabel('warn'), /黄/);
  assert.match(severityLabel('danger'), /红/);
});

test('latency panel keeps video, AI, audio and control meanings separate', () => {
  const view = buildLatencyPanel({
    mediaStats: {
      window_ms: 5000,
      video: {
        stages_ms: {
          capture_to_eis: summary(2, 3, 4),
          eis_to_encode: summary(1, 2, 3),
          encode: summary(8, 12, 15),
          encode_to_send: summary(1, 2, 3),
          send_queue: summary(1, 2, 3),
          send: summary(0.4, 0.8, 1.0),
        },
      },
      ai: {
        available: true,
        frames: 250,
        frames_dropped_ttl: 2,
        stages_ms: { seg: summary(35, 50, 60), total: summary(80, 95, 110) },
      },
      audio: {
        stages_ms: {
          capture_to_encode: summary(13, 15, 18),
          encode_to_send: summary(1, 2, 3),
        },
        browser_e2e: {
          valid: true, e2e_ms: 185, jitter_buffer_ms: 60, decode_ms: 0,
          playout_ms: 0, packets_received: 500, packets_lost: 1,
        },
      },
      browser_e2e: {
        valid: true,
        e2e_ms: summary(180, 250, 280, 150),
      },
      clock: { valid: true, offset_ms: 123.4, uncertainty_ms: 0.8, samples: 10 },
      frames: [
        {
          id: 7, rtp: 9000, cap: 1000, eis: 1002, e0: 1003, e1: 1011,
          s0: 1012, s1: 1012.5,
        },
      ],
    },
    telemetry: {
      vehicle: { control_latency_p95_ms: 21.5, arbiter_latency_p95_ms: 4.25 },
    },
  });
  assert.equal(view.e2e.valid, true);
  assert.equal(view.e2e.source, 'media_stats');
  assert.equal(view.e2e.level, 'warn');
  assert.match(view.e2e.text, /p50 180\.00 \/ p95 250\.00 \/ p99 280\.00 ms \(n=150\)/);
  assert.match(view.clock.text, /offset 123\.40 ± 0\.80 ms/);
  assert.match(view.videoStages.find((row) => row.key === 'encode').text, /p95 12\.00/);
  assert.match(view.videoStages.find((row) => row.key === 'send').text, /p95 0\.80/);
  assert.equal(view.ai.available, true);
  assert.match(view.ai.text, /不计入视频 e2e/);
  assert.match(view.ai.stages.find((row) => row.key === 'seg').text, /p95 50\.00/);
  assert.match(view.audio.stages[0].text, /p95 15\.00/);
  assert.match(view.audio.browser.text, /185\.0 ms/);
  assert.match(view.control.text, /21\.50 ms/);
  assert.match(view.control.text, /不计入媒体 e2e/);
  assert.equal(view.control.control_p95_ms, 21.5);
  assert.match(view.frames.text, /#7  9000/);
  assert.match(view.frames.text, /2\.00  1\.00  8\.00  1\.00  0\.50  12\.50/);
  assert.equal(view.frames.rows[0].robot_total_ms, 12.5);
});

test('latency panel falls back to local e2e stats and marks red above 300 ms', () => {
  const local = { count: 30, p50_ms: 180, p95_ms: 350, p99_ms: 400, mean_ms: 190, last_ms: 200 };
  const view = buildLatencyPanel({
    mediaStats: { browser_e2e: { valid: true, e2e_ms: summary(0, 0, 0, 0) } },
    localE2e: local,
    clock: { valid: true, offset_ms: 1000, uncertainty_ms: 1, samples: 3 },
  });
  assert.equal(view.e2e.valid, true);
  assert.equal(view.e2e.source, 'local');
  assert.equal(view.e2e.level, 'danger');
  assert.equal(view.ai.available, false);
  assert.match(view.ai.text, /未启用或未上报/);
  assert.match(view.control.text, /等待 Data 遥测/);
  assert.equal(view.audio.browser.valid, false);
});

test('recent frame rows compute per-stage deltas and tolerate missing fields', () => {
  const rows = frameStageRows([
    { frame_id: 1, rtp_ts: 900, capture_mono: 10, eis_done: 12, encode_start: 13,
      encode_done: 20, send_mono: 21, send_done: 21.5, keyframe: false, bytes: 99 },
    { frame_id: 2, rtp_ts: 1800, capture_mono: 20, eis_done: 22 },
    null,
  ]);
  assert.equal(rows.length, 2);
  assert.equal(rows[0].capture_to_eis_ms, 2);
  assert.equal(rows[0].encode_ms, 7);
  assert.equal(rows[0].send_ms, 0.5);
  assert.equal(rows[1].encode_ms, null);
  assert.match(formatRecentFrames([]), /等待最近帧明细/);
});
