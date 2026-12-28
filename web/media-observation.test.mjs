import { test } from 'node:test';
import assert from 'node:assert/strict';
import {
  ClockOffsetFilter,
  MAX_E2E_SAMPLES_PER_REPORT,
  audioCaptureMonoMsFromRtp,
  audioRtpTimestampFromCaptureMonoMs,
  e2eMs,
  e2eWithClockOffsetMs,
  pruneE2eWindow,
  pushE2eWindowSample,
  summarizeLatencySamples,
  takeE2eReportSamples,
  videoCaptureMonoMsFromRtp,
  videoRtpTimestampFromCaptureMonoMs,
} from './media-observation.js';

test('clock offset filter follows the minimum-rtt ticket 14 rule', () => {
  const filter = new ClockOffsetFilter({ maxSamples: 10 });
  assert.equal(filter.valid(), false);
  // RTT 10, 14, 100: only the first two are <= 1.5 * min RTT.
  filter.add(1000, 5000, 1010); // offset 3995, rtt 10
  filter.add(2000, 6010, 2014); // offset 4003, rtt 14
  filter.add(3000, 7000, 3100); // offset 3950, rtt 100 (rejected)
  assert.equal(filter.valid(), true);
  assert.equal(filter.minRttMs(), 10);
  assert.equal(filter.offsetMs(), 3999);
  assert.equal(filter.spreadMs(), 8);
  assert.equal(filter.uncertaintyMs(), 13);
  // Invalid samples are ignored.
  assert.equal(filter.add(NaN, 1, 2), null);
  filter.reset();
  assert.equal(filter.valid(), false);
});

test('audio rtp timestamps round-trip near the reference and across wrap', () => {
  const captureMs = 12345.678;
  const rtp = audioRtpTimestampFromCaptureMonoMs(captureMs);
  assert.equal(rtp, 592592);
  assert.ok(Math.abs(audioCaptureMonoMsFromRtp(rtp, captureMs) - captureMs) < 0.021);
  // 2^32 ticks at 48 kHz is 89478.485 s. Start just before the wrap.
  const beforeWrapMs = 89478485;
  const wrappedRtp = audioRtpTimestampFromCaptureMonoMs(beforeWrapMs);
  const laterRtp = audioRtpTimestampFromCaptureMonoMs(beforeWrapMs + 500);
  assert.ok(laterRtp < wrappedRtp);
  const recovered = audioCaptureMonoMsFromRtp(laterRtp, beforeWrapMs + 500);
  assert.ok(Math.abs(recovered - (beforeWrapMs + 500)) < 1);
});

test('e2e helpers use the robot monotonic clock convention', () => {
  assert.equal(e2eMs(1185, 1000), 185);
  assert.ok(Math.abs(e2eWithClockOffsetMs(200, 123.4, 138.4) - 185) < 1e-9);
  assert.equal(e2eMs('bad', 1000), 0);
});

test('video rtp timestamp maps directly to robot monotonic capture time across wrap', () => {
  const captureMs = 12345.678;
  const rtp = videoRtpTimestampFromCaptureMonoMs(captureMs);
  assert.ok(Math.abs(videoCaptureMonoMsFromRtp(rtp, captureMs) - captureMs) < 0.012);
  // 2^32 ticks at 90 kHz is about 13.25 h; unwrap near the perception capture.
  const beforeWrap = (2 ** 32) / 90;
  const wrapped = videoRtpTimestampFromCaptureMonoMs(beforeWrap + 50);
  assert.ok(wrapped < 90000);
  const recovered = videoCaptureMonoMsFromRtp(wrapped, beforeWrap + 50);
  assert.ok(Math.abs(recovered - (beforeWrap + 50)) < 0.012);
  const older = videoCaptureMonoMsFromRtp(
    videoRtpTimestampFromCaptureMonoMs(beforeWrap - 50), beforeWrap);
  assert.ok(Math.abs(older - (beforeWrap - 50)) < 0.012);
});

test('latency sample summary uses nearest-rank percentiles like the robot', () => {
  const summary = summarizeLatencySamples([50, 10, 20, 30, 40, -1, NaN]);
  assert.equal(summary.count, 5);
  assert.equal(summary.last_ms, 40);
  assert.equal(summary.mean_ms, 30);
  assert.equal(summary.p50_ms, 30);
  assert.equal(summary.p95_ms, 50);
  assert.equal(summary.p99_ms, 50);
  assert.deepEqual(summarizeLatencySamples([]), {
    count: 0, last_ms: 0, mean_ms: 0, p50_ms: 0, p95_ms: 0, p99_ms: 0,
  });
});

test('e2e report batching keeps a full 240 fps second and caps at 512', () => {
  assert.equal(MAX_E2E_SAMPLES_PER_REPORT, 512);
  const at240 = Array.from({ length: 240 }, (_, i) => i + 0.5);
  const taken = takeE2eReportSamples(at240);
  assert.equal(taken.length, 240);
  assert.equal(taken[0], 0.5);
  assert.equal(taken[239], 239.5);
  assert.equal(at240.length, 0);
  const overflow = Array.from({ length: 600 }, (_, i) => i);
  const capped = takeE2eReportSamples(overflow);
  assert.equal(capped.length, 512);
  assert.equal(capped[0], 88);
  assert.equal(capped[511], 599);
  assert.deepEqual(takeE2eReportSamples(null), []);
});

test('e2e window helper keeps a rolling five second window', () => {
  const entries = [];
  pushE2eWindowSample(entries, 1000, 40);
  pushE2eWindowSample(entries, 6001, 50);
  assert.deepEqual(entries, [{ at: 6001, ms: 50 }]);
  pushE2eWindowSample(entries, 11000, 60);
  assert.deepEqual(entries.map((entry) => entry.ms), [50, 60]);
  pruneE2eWindow(entries, 16000);
  assert.deepEqual(entries.map((entry) => entry.ms), [60]);
  assert.deepEqual(pruneE2eWindow([], 0), []);
});
