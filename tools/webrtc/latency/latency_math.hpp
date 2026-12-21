// Latency measurement primitives for ticket 05 (latency acceptance seam).
// Pure C++17, no external dependencies so the same code runs on the VM and
// on the RK3588 board. Conventions:
//   robot clock = CLOCK_MONOTONIC, microseconds (capture_mono_us)
//   browser clock = performance.now() milliseconds
//   clock offset = robot_mono_ms - browser_perf_ms (per ping/pong in ticket 14)
//   e2e = (expectedDisplayTime_ms + offset_ms) - capture_mono_ms
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <deque>
#include <vector>

namespace latency_math {

constexpr uint32_t kRtpClockRate = 90000;
constexpr uint32_t kRtpMod = 0xFFFFFFFFu;

// rtp_ts = (capture_mono_us * 9 / 100) & 0xFFFFFFFF  (90 kHz, mod 2^32).
inline uint32_t rtpFromUs(uint64_t capture_mono_us) {
  return static_cast<uint32_t>(((capture_mono_us * 9ULL) / 100ULL) & kRtpMod);
}

// Unwrap a 32-bit RTP timestamp given the previous unwrapped value.
// Returns false when the signed 32-bit delta exceeds max_step (session reset,
// ICE restart, or a gap longer than max_step ticks). The caller resets the
// baseline in that case instead of inventing a huge delta.
inline bool unwrapRtp(uint64_t prev_unwrapped, uint32_t ts32, uint32_t max_step,
                      uint64_t* out) {
  const int32_t diff = static_cast<int32_t>(ts32 - static_cast<uint32_t>(prev_unwrapped));
  if (diff > static_cast<int32_t>(max_step) ||
      diff < -static_cast<int32_t>(max_step)) {
    return false;
  }
  *out = static_cast<uint64_t>(static_cast<int64_t>(prev_unwrapped) + diff);
  return true;
}

// RTP ticks -> microseconds (exact rational, keeps sub-tick precision).
inline double rtpToUs(uint64_t unwrapped) {
  return static_cast<double>(unwrapped) * 100.0 / 9.0;
}

struct PingSample {
  double t0_ms;   // browser send time (performance.now)
  double t1_ms;   // robot receive/reply time (robot monotonic ms)
  double t3_ms;   // browser receive time (performance.now)
  double rtt_ms;
  double offset_ms;  // robot_mono - browser_perf
};

// Ticket 14 clock filter: keep the last `max_samples`, keep samples with
// rtt <= 1.5 * min_rtt, take the median offset. uncertainty = min_rtt/2 +
// sample spread (max - min of the kept offsets).
class ClockOffsetFilter {
 public:
  explicit ClockOffsetFilter(size_t max_samples = 10) : max_samples_(max_samples) {}

  PingSample add(double t0_ms, double t1_ms, double t3_ms) {
    PingSample s;
    s.t0_ms = t0_ms;
    s.t1_ms = t1_ms;
    s.t3_ms = t3_ms;
    s.rtt_ms = std::max(0.0, t3_ms - t0_ms);
    s.offset_ms = t1_ms - (t0_ms + t3_ms) * 0.5;
    samples_.push_back(s);
    while (samples_.size() > max_samples_) samples_.pop_front();
    return s;
  }

  void reset() { samples_.clear(); }
  size_t size() const { return samples_.size(); }

  bool valid() const { return !samples_.empty(); }

  double minRttMs() const {
    double m = samples_.empty() ? 0.0 : samples_.front().rtt_ms;
    for (const auto& s : samples_) m = std::min(m, s.rtt_ms);
    return m;
  }

  double offsetMs() const {
    if (samples_.empty()) return 0.0;
    const double min_rtt = minRttMs();
    std::vector<double> kept;
    for (const auto& s : samples_) {
      if (s.rtt_ms <= 1.5 * min_rtt + 1e-9) kept.push_back(s.offset_ms);
    }
    if (kept.empty()) kept.push_back(samples_.back().offset_ms);
    std::sort(kept.begin(), kept.end());
    const size_t n = kept.size();
    return n % 2 ? kept[n / 2] : 0.5 * (kept[n / 2 - 1] + kept[n / 2]);
  }

  double spreadMs() const {
    if (samples_.empty()) return 0.0;
    const double min_rtt = minRttMs();
    double lo = 0.0, hi = 0.0;
    bool any = false;
    for (const auto& s : samples_) {
      if (s.rtt_ms <= 1.5 * min_rtt + 1e-9) {
        if (!any) { lo = hi = s.offset_ms; any = true; }
        else { lo = std::min(lo, s.offset_ms); hi = std::max(hi, s.offset_ms); }
      }
    }
    return any ? hi - lo : 0.0;
  }

  // min RTT/2 + sample spread, the ticket-14 error bound.
  double uncertaintyMs() const { return minRttMs() * 0.5 + spreadMs(); }

  const std::deque<PingSample>& samples() const { return samples_; }

 private:
  size_t max_samples_;
  std::deque<PingSample> samples_;
};

// Nearest-rank percentile over a copy (p in [0,1]).
inline double percentile(std::vector<double> v, double p) {
  if (v.empty()) return 0.0;
  std::sort(v.begin(), v.end());
  size_t idx = static_cast<size_t>(std::ceil(p * static_cast<double>(v.size())));
  if (idx == 0) idx = 1;
  if (idx > v.size()) idx = v.size();
  return v[idx - 1];
}

// Sliding-window frame stats. Capacity 512 frames; window 5 s by default.
struct FrameSample {
  uint32_t frame_id = 0;
  uint32_t rtp_ts = 0;
  int64_t capture_us = 0;
  int64_t eis_done_us = 0;
  int64_t encode_start_us = 0;
  int64_t encode_done_us = 0;
  int64_t send_us = 0;
};

class WindowStats {
 public:
  explicit WindowStats(size_t capacity = 512, int64_t window_us = 5000000)
      : capacity_(capacity), window_us_(window_us) {}

  void add(const FrameSample& s) {
    frames_.push_back(s);
    while (frames_.size() > capacity_) frames_.pop_front();
  }

  // Drop frames older than window_us relative to `now_us`.
  void trim(int64_t now_us) {
    while (!frames_.empty() && now_us - frames_.front().capture_us > window_us_)
      frames_.pop_front();
  }

  struct Segment {
    double p50 = 0, p95 = 0, p99 = 0;
    size_t n = 0;
  };

  static Segment seg(std::vector<double> v) {
    Segment s;
    s.n = v.size();
    if (v.empty()) return s;
    s.p50 = percentile(v, 0.50);
    s.p95 = percentile(v, 0.95);
    s.p99 = percentile(v, 0.99);
    return s;
  }

  // All values in milliseconds. Returns empty segments when no samples.
  // `send_queue` is reserved: the probe sends each access unit synchronously
  // from its sender loop, so there is no queued time to report yet (always 0).
  void segments(int64_t now_us, Segment* capture_to_eis, Segment* eis_to_encode,
                Segment* encode, Segment* encode_to_send, Segment* send_queue) {
    trim(now_us);
    std::vector<double> a, b, c, d, e;
    for (const auto& f : frames_) {
      a.push_back((f.eis_done_us - f.capture_us) / 1000.0);
      b.push_back((f.encode_start_us - f.eis_done_us) / 1000.0);
      c.push_back((f.encode_done_us - f.encode_start_us) / 1000.0);
      d.push_back((f.send_us - f.encode_done_us) / 1000.0);
      e.push_back(0.0);
    }
    *capture_to_eis = seg(a);
    *eis_to_encode = seg(b);
    *encode = seg(c);
    *encode_to_send = seg(d);
    *send_queue = seg(e);
  }

  const std::deque<FrameSample>& frames() const { return frames_; }
  size_t size() const { return frames_.size(); }

 private:
  size_t capacity_;
  int64_t window_us_;
  std::deque<FrameSample> frames_;
};

// e2e (capture SOF -> expectedDisplayTime) with the robot-clock offset.
inline double e2eMs(double expected_display_ms, double offset_ms, double capture_ms) {
  return expected_display_ms + offset_ms - capture_ms;
}

// Delta_align = t_v - t_c. Negative values mean the video frame is older than
// the perception result; the consumer must wait for the matching frame
// (Delta_align = 0) instead of predicting a future frame.
inline double alignMs(double t_v_ms, double t_c_ms) {
  return t_v_ms - t_c_ms;
}
inline double alignForOverlayMs(double t_v_ms, double t_c_ms) {
  const double a = alignMs(t_v_ms, t_c_ms);
  return a < 0.0 ? 0.0 : a;
}

}  // namespace latency_math
