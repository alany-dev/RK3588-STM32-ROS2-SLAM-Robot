// Frame metadata ring buffer for the Web console (native ES module, no build
// step).  AV sends one `frame_meta` record per encoded video frame over the
// reliable `av-control` DataChannel; the browser keeps the most recent 1-2 s
// so a video frame's rVFC `rtpTimestamp` can be matched to its capture time,
// EIS transform and pose.

// Same derivation as the robot side: CLOCK_MONOTONIC SOF scaled to 90 kHz and
// truncated to 32 bits.  Exported so a browser can sanity-check a record.
export function rtpTimestampFromCaptureMonoNs(captureTsMonoNs) {
  const ns = BigInt(Math.trunc(Number(captureTsMonoNs) || 0));
  if (ns <= 0n) return 0;
  const seconds = ns / 1000000000n;
  const remainder = ns % 1000000000n;
  const ticks = seconds * 90000n + (remainder * 90000n) / 1000000000n;
  return Number(ticks & 0xffffffffn) >>> 0;
}

function signedRtpDelta(candidate, reference) {
  // Shortest signed distance on the 32-bit RTP circle. `| 0` gives the
  // wrap-aware signed 32-bit difference.
  return ((candidate >>> 0) - (reference >>> 0)) | 0;
}

export class FrameMetaRingBuffer {
  constructor({ windowMs = 1500, maxRecords = 256 } = {}) {
    this.windowNs = Math.max(1, Math.round(windowMs * 1e6));
    this.maxRecords = Math.max(1, Math.floor(maxRecords));
    this.records = [];
  }

  // Returns true when the message was accepted as a frame_meta record.
  push(meta) {
    if (!meta || typeof meta !== 'object') return false;
    if (meta.type !== undefined && meta.type !== 'frame_meta') return false;
    const captureTs = Number(meta.capture_ts_mono_ns);
    if (!Number.isFinite(captureTs)) return false;
    const rtp = Number(meta.rtp_timestamp) >>> 0;
    let extendedRtp = rtp;
    if (this.records.length > 0) {
      const latest = this.records[this.records.length - 1];
      extendedRtp = latest.extendedRtp +
        signedRtpDelta(rtp, latest.rtp);
    }
    this.records.push({ meta, rtp, extendedRtp });
    this.prune(captureTs);
    return true;
  }

  prune(newestCaptureTs = null) {
    const newest = newestCaptureTs === null
      ? (this.records.length > 0
        ? Number(this.records[this.records.length - 1].meta.capture_ts_mono_ns)
        : 0)
      : newestCaptureTs;
    while (this.records.length > 0) {
      const frontTs = Number(this.records[0].meta.capture_ts_mono_ns);
      if (newest - frontTs <= this.windowNs) break;
      this.records.shift();
    }
    while (this.records.length > this.maxRecords) {
      this.records.shift();
    }
  }

  // Matches the RTP timestamp reported by requestVideoFrameCallback or
  // WebRTC stats.  `tolerance` is in 90 kHz ticks (0 = exact).  Returns the
  // original frame_meta object or null.
  findByRtpTimestamp(rtpTimestamp, tolerance = 0) {
    const value = Number(rtpTimestamp);
    if (!Number.isFinite(value) || this.records.length === 0) return null;
    const latest = this.records[this.records.length - 1];
    const targetExtended = latest.extendedRtp +
      signedRtpDelta(value, latest.rtp);
    let best = null;
    let bestDistance = Infinity;
    for (const record of this.records) {
      const distance = Math.abs(record.extendedRtp - targetExtended);
      if (distance < bestDistance) {
        bestDistance = distance;
        best = record;
      }
    }
    if (best === null || bestDistance > tolerance) return null;
    return best.meta;
  }

  // Nearest frame regardless of distance; callers decide whether the nearest
  // neighbour is close enough for a fallback and report its uncertainty.
  nearestByRtpTimestamp(rtpTimestamp) {
    const value = Number(rtpTimestamp);
    if (!Number.isFinite(value) || this.records.length === 0) return null;
    const latest = this.records[this.records.length - 1];
    const targetExtended = latest.extendedRtp +
      signedRtpDelta(value, latest.rtp);
    let best = null;
    let bestDistance = Infinity;
    for (const record of this.records) {
      const distance = Math.abs(record.extendedRtp - targetExtended);
      if (distance < bestDistance) {
        bestDistance = distance;
        best = record;
      }
    }
    return best === null ? null : {
      meta: best.meta,
      deltaTicks: bestDistance,
      extendedRtp: best.extendedRtp,
    };
  }

  findByCaptureTs(captureTsMonoNs) {
    const target = Number(captureTsMonoNs);
    if (!Number.isFinite(target) || this.records.length === 0) return null;
    let best = null;
    let bestDistance = Infinity;
    for (const record of this.records) {
      const distance = Math.abs(
        Number(record.meta.capture_ts_mono_ns) - target);
      if (distance < bestDistance) {
        bestDistance = distance;
        best = record;
      }
    }
    return best === null ? null : best.meta;
  }

  latest() {
    return this.records.length === 0
      ? null
      : this.records[this.records.length - 1].meta;
  }

  get size() { return this.records.length; }

  clear() { this.records = []; }
}