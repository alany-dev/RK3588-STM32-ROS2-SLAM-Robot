// Media observation helpers for the Web console (native ES module, no build
// step). The robot exposes av-control ping/pong and expects browser e2e
// reports to carry:
//   clockOffset = robot_mono_ms - browser_perf_ms
//   clockOffsetUncertainty = min_rtt_ms / 2 + offset_spread_ms
// computed with the same minimum-RTT filter as the benchmark tooling
// (ticket 05/14). Audio RTP timestamps are the robot CLOCK_MONOTONIC capture
// time scaled to 48 kHz; the browser unwraps them near the current robot
// monotonic estimate so an audio e2e latency can be reported back.

export const kAudioRtpClockRate = 48000;

// Minimum-RTT offset filter: keep the last maxSamples ping samples, retain
// samples whose RTT is <= 1.5 * min_rtt, take the median offset and report
// min_rtt / 2 + spread as the uncertainty bound.
export class ClockOffsetFilter {
  constructor({ maxSamples = 10 } = {}) {
    this.maxSamples = Math.max(1, Math.floor(maxSamples));
    this.samples = [];
  }

  // t0/t3 are browser performance.now() ms; t1 is robot monotonic ms from pong.
  add(t0, t1, t3) {
    if (!Number.isFinite(t0) || !Number.isFinite(t1) || !Number.isFinite(t3)) {
      return null;
    }
    const sample = {
      t0,
      t1,
      t3,
      rttMs: Math.max(0, t3 - t0),
      offsetMs: t1 - (t0 + t3) / 2,
    };
    this.samples.push(sample);
    while (this.samples.length > this.maxSamples) this.samples.shift();
    return sample;
  }

  reset() {
    this.samples.length = 0;
  }

  valid() {
    return this.samples.length > 0;
  }

  minRttMs() {
    let min = Infinity;
    for (const sample of this.samples) min = Math.min(min, sample.rttMs);
    return Number.isFinite(min) ? min : 0;
  }

  offsetMs() {
    const kept = this.#keptOffsets();
    if (kept.length === 0) return 0;
    const n = kept.length;
    return n % 2 ? kept[(n - 1) / 2] : (kept[n / 2 - 1] + kept[n / 2]) / 2;
  }

  spreadMs() {
    const kept = this.#keptOffsets();
    return kept.length === 0 ? 0 : kept[kept.length - 1] - kept[0];
  }

  uncertaintyMs() {
    return this.minRttMs() / 2 + this.spreadMs();
  }

  #keptOffsets() {
    if (this.samples.length === 0) return [];
    const minRtt = this.minRttMs();
    return this.samples
      .filter((sample) => sample.rttMs <= 1.5 * minRtt + 1e-9)
      .map((sample) => sample.offsetMs)
      .sort((a, b) => a - b);
  }
}

// Robot monotonic capture time (ms) -> 48 kHz RTP timestamp, mirroring the
// robot-side derivation and 32-bit wrap.
export function audioRtpTimestampFromCaptureMonoMs(captureMonoMs) {
  if (!Number.isFinite(captureMonoMs) || captureMonoMs <= 0) return 0;
  const ticks = Math.floor(captureMonoMs * (kAudioRtpClockRate / 1000));
  return ticks >>> 0;
}

// Unwraps a 32-bit 48 kHz RTP timestamp to the robot monotonic capture time
// (ms) closest to referenceRobotMonoMs. referenceRobotMonoMs is normally
// performance.now() + clockOffsetMs, which is within a jitter buffer of the
// packet's capture time.
export function audioCaptureMonoMsFromRtp(
  rtpTimestamp, referenceRobotMonoMs)
{
  const ticksPerMs = kAudioRtpClockRate / 1000;
  const referenceTicks = Math.floor(
    Number(referenceRobotMonoMs) * ticksPerMs);
  const reference32 = referenceTicks >>> 0;
  const delta = ((Number(rtpTimestamp) >>> 0) - reference32) | 0;
  return (referenceTicks + delta) / ticksPerMs;
}

// e2e = expected playout/display robot-monotonic ms - capture monotonic ms.
// expectedRobotMonoMs is the browser playout/display timestamp converted with
// the clock offset (browserPerfMs + offsetMs).
export function e2eMs(expectedRobotMonoMs, captureMonoMs) {
  const value = Number(expectedRobotMonoMs) - Number(captureMonoMs);
  return Number.isFinite(value) ? value : 0;
}

// Convenience form matching the ticket 05 formula:
// e2e = expectedDisplayOrPlayoutMs + clockOffsetMs - captureMonoMs.
export function e2eWithClockOffsetMs(
  expectedBrowserPerfMs, clockOffsetMs, captureMonoMs)
{
  return Number(expectedBrowserPerfMs) + Number(clockOffsetMs) -
    Number(captureMonoMs);
}
