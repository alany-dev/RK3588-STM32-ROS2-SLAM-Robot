// Copyright 2026 alany-dev
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in
// all copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL
// THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
// THE SOFTWARE.
#include "robot_webrtc/av/webrtc/media_stats.hpp"

#include <algorithm>
#include <cmath>
#include <deque>
#include <mutex>
#include <utility>
#include <vector>

namespace robot_webrtc::av
{
namespace
{
constexpr int64_t kLatencyWindowNs = 5'000'000'000LL;

double percentile(const std::vector<double> & sorted, double fraction)
{
  if (sorted.empty()) {
    return 0.0;
  }
  const double clamped = std::clamp(fraction, 0.0, 1.0);
  size_t index = static_cast<size_t>(
    std::ceil(clamped * static_cast<double>(sorted.size())));
  if (index == 0) {
    index = 1;
  }
  if (index > sorted.size()) {
    index = sorted.size();
  }
  return sorted[index - 1];
}

// Time-windowed stage summary: samples older than the rolling window are
// dropped at snapshot time so media_stats reflects the last 5 s, not a
// lifetime average.
class StageAccumulator
{
public:
  void add(int64_t start_ns, int64_t end_ns, int64_t sample_ns)
  {
    if (start_ns <= 0 || end_ns <= 0 || end_ns < start_ns) {
      return;
    }
    const double ms = static_cast<double>(end_ns - start_ns) / 1'000'000.0;
    add_value(sample_ns > 0 ? sample_ns : end_ns, ms);
  }

  void add_value(int64_t sample_ns, double ms)
  {
    if (!std::isfinite(ms) || ms < 0.0) {
      return;
    }
    last_ms_ = ms;
    samples_.emplace_back(sample_ns, ms);
    while (samples_.size() > kMaxSamples) {
      samples_.pop_front();
    }
  }

  StageLatencySummary summary(int64_t now_ns) const
  {
    StageLatencySummary out;
    std::vector<double> values;
    values.reserve(samples_.size());
    const int64_t cutoff = now_ns - kLatencyWindowNs;
    for (const auto & sample : samples_) {
      if (now_ns > 0 && sample.first < cutoff) {
        continue;
      }
      if (now_ns > 0 && sample.first > now_ns) {
        continue;
      }
      values.push_back(sample.second);
    }
    out.last_ms = last_ms_;
    out.count = values.size();
    if (values.empty()) {
      return out;
    }
    double sum = 0.0;
    for (const double value : values) {
      sum += value;
    }
    out.mean_ms = sum / static_cast<double>(values.size());
    std::sort(values.begin(), values.end());
    out.p50_ms = percentile(values, 0.50);
    out.p95_ms = percentile(values, 0.95);
    out.p99_ms = percentile(values, 0.99);
    return out;
  }

private:
  static constexpr size_t kMaxSamples = 512;
  std::deque<std::pair<int64_t, double>> samples_;
  double last_ms_ = 0.0;
};

int64_t age_ms_int(int64_t now_ns, int64_t then_ns)
{
  if (then_ns <= 0 || now_ns <= then_ns) {
    return 0;
  }
  return (now_ns - then_ns) / 1'000'000LL;
}
}  // namespace

class MediaStatsCollector::Impl
{
public:
  struct Streams
  {
    RtpCounters rtp;
    RtcpCounters rtcp;
  };

  void observe_video_frame(
    int64_t capture_ns, int64_t eis_done_ns, int64_t encode_submit_ns,
    int64_t encode_done_ns, int64_t send_ns, bool keyframe, size_t bytes,
    uint64_t frame_id, uint32_t rtp_timestamp, int64_t send_done_ns)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    video_.frames++;
    if (keyframe) {
      video_.keyframes++;
    }
    video_.bytes += bytes;
    capture_to_eis_.add(capture_ns, eis_done_ns, eis_done_ns);
    eis_to_encode_.add(eis_done_ns, encode_submit_ns, encode_submit_ns);
    encode_.add(encode_submit_ns, encode_done_ns, encode_done_ns);
    const int64_t send_end_ns = send_done_ns > 0 ? send_done_ns : send_ns;
    encode_to_send_.add(encode_done_ns, send_end_ns, send_end_ns);
    send_queue_.add(encode_done_ns, send_ns, send_ns);
    if (send_done_ns > 0) {
      send_.add(send_ns, send_done_ns, send_done_ns);
    }
    VideoFrameDetail detail;
    detail.frame_id = frame_id;
    detail.rtp_timestamp = rtp_timestamp;
    detail.capture_ts_mono_ns = capture_ns;
    detail.eis_done_ts_mono_ns = eis_done_ns;
    detail.encode_submit_ts_mono_ns = encode_submit_ns;
    detail.encode_done_ts_mono_ns = encode_done_ns;
    detail.send_ts_mono_ns = send_ns;
    detail.send_done_ts_mono_ns = send_done_ns;
    detail.keyframe = keyframe;
    detail.bytes = bytes;
    recent_frames_.push_back(detail);
    while (recent_frames_.size() > kMaxRecentFrames) {
      recent_frames_.pop_front();
    }
  }

  void observe_browser_e2e(double e2e_ms, int64_t now_ns)
  {
    if (!std::isfinite(e2e_ms) || e2e_ms <= 0.0 || e2e_ms >= 5000.0) {
      return;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    browser_e2e_latency_.add_value(now_ns, e2e_ms);
  }

  void observe_audio_packet(
    int64_t capture_ns, int64_t encoded_ns, int64_t sent_ns, size_t bytes)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    audio_.packets_encoded++;
    audio_.packets_sent++;
    audio_.bytes_sent += bytes;
    audio_capture_to_encode_.add(capture_ns, encoded_ns, encoded_ns);
    audio_encode_to_send_.add(encoded_ns, sent_ns, sent_ns);
  }

  void observe_audio_remote_packet(size_t bytes)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    audio_.packets_received++;
    audio_.bytes_received += bytes;
  }

  void note_rtp_sent(MediaKind kind, size_t bytes)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    RtpCounters & counters = stream(kind).rtp;
    counters.packets_sent++;
    counters.bytes_sent += bytes;
  }

  void note_rtp_received(MediaKind kind, size_t bytes)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    RtpCounters & counters = stream(kind).rtp;
    counters.packets_received++;
    counters.bytes_received += bytes;
  }

  void note_rtcp_sent(MediaKind kind, RtcpKind rtcp_kind)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    RtcpCounters & counters = stream(kind).rtcp;
    counters.packets_sent++;
    counters.sr_sent += rtcp_kind == RtcpKind::kSr ? 1 : 0;
    counters.rr_sent += rtcp_kind == RtcpKind::kRr ? 1 : 0;
  }

  void note_rtcp_received(MediaKind kind, RtcpKind rtcp_kind)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    RtcpCounters & counters = stream(kind).rtcp;
    counters.packets_received++;
    switch (rtcp_kind) {
      case RtcpKind::kSr: counters.sr_received++; break;
      case RtcpKind::kRr: counters.rr_received++; break;
      case RtcpKind::kNack: counters.nack_received++; break;
      case RtcpKind::kPli: counters.pli_received++; break;
      case RtcpKind::kFir: counters.fir_received++; break;
      case RtcpKind::kRemb: counters.remb_received++; break;
      case RtcpKind::kOther: break;
    }
  }

  void note_rtcp_report(
    MediaKind kind, double fraction_lost, uint32_t packets_lost,
    double jitter_ms)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    RtcpCounters & counters = stream(kind).rtcp;
    counters.report_valid = true;
    counters.last_fraction_lost = fraction_lost;
    counters.last_packets_lost = packets_lost;
    counters.last_jitter_ms = jitter_ms;
  }

  Streams & stream(MediaKind kind)
  {
    return kind == MediaKind::kVideo ? video_streams_ : audio_streams_;
  }

  mutable std::mutex mutex_;
  VideoLatencyStats video_;
  AudioLatencyStats audio_;
  StageAccumulator capture_to_eis_;
  StageAccumulator eis_to_encode_;
  StageAccumulator encode_;
  StageAccumulator encode_to_send_;
  StageAccumulator send_queue_;
  StageAccumulator send_;
  StageAccumulator browser_e2e_latency_;
  StageAccumulator audio_capture_to_encode_;
  StageAccumulator audio_encode_to_send_;
  Streams video_streams_;
  Streams audio_streams_;
  AudioMediaState audio_media_;
  AiBranchMetrics ai_;
  BrowserE2eMetrics browser_e2e_;
  BrowserAudioE2eMetrics audio_browser_e2e_;
  ClockOffsetMetrics clock_;
  std::deque<VideoFrameDetail> recent_frames_;
  int64_t browser_e2e_last_ns_ = 0;
  int64_t clock_last_ns_ = 0;
  bool quality_valid_ = false;
  int quality_level_ = 0;
  AdaptiveVideoParams quality_params_;
  static constexpr size_t kMaxRecentFrames = 30;
};

MediaStatsCollector::MediaStatsCollector()
: impl_(std::make_unique<Impl>())
{
}

MediaStatsCollector::~MediaStatsCollector() = default;

void MediaStatsCollector::observe_video_frame(
  int64_t capture_ns, int64_t eis_done_ns, int64_t encode_submit_ns,
  int64_t encode_done_ns, int64_t send_ns, bool keyframe, size_t bytes,
  uint64_t frame_id, uint32_t rtp_timestamp, int64_t send_done_ns)
{
  impl_->observe_video_frame(
    capture_ns, eis_done_ns, encode_submit_ns, encode_done_ns, send_ns,
    keyframe, bytes, frame_id, rtp_timestamp, send_done_ns);
}

void MediaStatsCollector::observe_audio_packet(
  int64_t capture_ns, int64_t encoded_ns, int64_t sent_ns, size_t bytes)
{
  impl_->observe_audio_packet(capture_ns, encoded_ns, sent_ns, bytes);
}

void MediaStatsCollector::observe_audio_remote_packet(size_t bytes)
{
  impl_->observe_audio_remote_packet(bytes);
}

void MediaStatsCollector::note_rtp_sent(MediaKind kind, size_t bytes)
{
  impl_->note_rtp_sent(kind, bytes);
}

void MediaStatsCollector::note_rtp_received(MediaKind kind, size_t bytes)
{
  impl_->note_rtp_received(kind, bytes);
}

void MediaStatsCollector::note_rtcp_sent(MediaKind kind, RtcpKind rtcp_kind)
{
  impl_->note_rtcp_sent(kind, rtcp_kind);
}

void MediaStatsCollector::note_rtcp_received(MediaKind kind, RtcpKind rtcp_kind)
{
  impl_->note_rtcp_received(kind, rtcp_kind);
}

void MediaStatsCollector::note_rtcp_report(
  MediaKind kind, double fraction_lost, uint32_t packets_lost,
  double jitter_ms)
{
  impl_->note_rtcp_report(kind, fraction_lost, packets_lost, jitter_ms);
}

void MediaStatsCollector::set_browser_e2e(
  const BrowserE2eMetrics & metrics, const BrowserAudioE2eMetrics & audio,
  int64_t now_ns)
{
  std::lock_guard<std::mutex> lock(impl_->mutex_);
  impl_->browser_e2e_ = metrics;
  impl_->browser_e2e_.valid = true;
  impl_->audio_browser_e2e_ = audio;
  impl_->browser_e2e_last_ns_ = now_ns;
}

void MediaStatsCollector::set_clock_offset(
  double offset_ms, double uncertainty_ms, uint64_t samples, int64_t now_ns)
{
  std::lock_guard<std::mutex> lock(impl_->mutex_);
  impl_->clock_.valid = true;
  impl_->clock_.offset_ms = offset_ms;
  impl_->clock_.uncertainty_ms = uncertainty_ms;
  impl_->clock_.samples = samples;
  impl_->clock_last_ns_ = now_ns;
}

void MediaStatsCollector::observe_browser_e2e(double e2e_ms, int64_t now_ns)
{
  impl_->observe_browser_e2e(e2e_ms, now_ns);
}

void MediaStatsCollector::set_quality(
  int level, const AdaptiveVideoParams & params)
{
  std::lock_guard<std::mutex> lock(impl_->mutex_);
  impl_->quality_valid_ = true;
  impl_->quality_level_ = level;
  impl_->quality_params_ = params;
}

void MediaStatsCollector::set_audio_media_state(const AudioMediaState & state)
{
  std::lock_guard<std::mutex> lock(impl_->mutex_);
  impl_->audio_media_ = state;
}

void MediaStatsCollector::set_ai_branch_metrics(const AiBranchMetrics & metrics)
{
  std::lock_guard<std::mutex> lock(impl_->mutex_);
  impl_->ai_ = metrics;
}

MediaStatsSnapshot MediaStatsCollector::snapshot(int64_t now_ns) const
{
  std::lock_guard<std::mutex> lock(impl_->mutex_);
  MediaStatsSnapshot out;
  out.now_mono_ns = now_ns;
  out.window_ms = 5000;
  out.quality_valid = impl_->quality_valid_;
  out.quality_level = impl_->quality_level_;
  out.quality_params = impl_->quality_params_;
  out.video = impl_->video_;
  out.video.capture_to_eis = impl_->capture_to_eis_.summary(now_ns);
  out.video.eis_to_encode = impl_->eis_to_encode_.summary(now_ns);
  out.video.encode = impl_->encode_.summary(now_ns);
  out.video.encode_to_send = impl_->encode_to_send_.summary(now_ns);
  out.video.send_queue = impl_->send_queue_.summary(now_ns);
  out.video.send = impl_->send_.summary(now_ns);
  out.audio = impl_->audio_;
  out.audio.capture_to_encode =
    impl_->audio_capture_to_encode_.summary(now_ns);
  out.audio.encode_to_send =
    impl_->audio_encode_to_send_.summary(now_ns);
  out.audio_media = impl_->audio_media_;
  out.ai = impl_->ai_;
  out.video_rtp = impl_->video_streams_.rtp;
  out.audio_rtp = impl_->audio_streams_.rtp;
  out.video_rtcp = impl_->video_streams_.rtcp;
  out.audio_rtcp = impl_->audio_streams_.rtcp;
  out.browser_e2e = impl_->browser_e2e_;
  out.browser_e2e.e2e = impl_->browser_e2e_latency_.summary(now_ns);
  if (out.browser_e2e.valid) {
    out.browser_e2e.age_ms = age_ms_int(now_ns, impl_->browser_e2e_last_ns_);
  }
  out.audio_browser_e2e = impl_->audio_browser_e2e_;
  out.clock = impl_->clock_;
  if (out.clock.valid) {
    out.clock.age_ms = age_ms_int(now_ns, impl_->clock_last_ns_);
  }
  out.frames.assign(impl_->recent_frames_.begin(), impl_->recent_frames_.end());
  out.audio_packets_sent = out.audio.packets_sent;
  out.audio_bytes_sent = out.audio.bytes_sent;
  out.audio_packets_received = out.audio.packets_received;
  out.audio_bytes_received = out.audio.bytes_received;
  return out;
}
}  // namespace robot_webrtc::av
