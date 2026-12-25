import { test } from 'node:test';
import assert from 'node:assert/strict';
import {
  ClockOffsetFilter,
  audioCaptureMonoMsFromRtp,
  audioRtpTimestampFromCaptureMonoMs,
  e2eMs,
  e2eWithClockOffsetMs,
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
