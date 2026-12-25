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
#include <mutex>
#include <utility>

#include "robot_webrtc/common/metrics/latency_stats.hpp"

namespace robot_webrtc::av
{
namespace
{
constexpr size_t kLatencyWindow = 512;

class StageAccumulator
{
public:
  StageAccumulator()
  : stats_(kLatencyWindow)
  {
  }

  void add(int64_t start_ns, int64_t end_ns)
  {
    if (start_ns <= 0 || end_ns <= 0 || end_ns < start_ns) {
      return;
    }
    const double ms = static_cast<double>(end_ns - start_ns) / 1'000'000.0;
    last_ms_ = ms;
    sum_ms_ += ms;
    count_++;
    stats_.add(ms);
  }

  StageLatencySummary summary() const
  {
    StageLatencySummary out;
    out.count = count_;
    out.last_ms = last_ms_;
    out.mean_ms = count_ > 0 ? sum_ms_ / static_cast<double>(count_) : 0.0;
    out.p50_ms = stats_.percentile(0.50);
    out.p95_ms = stats_.percentile(0.95);
    out.p99_ms = stats_.percentile(0.99);
    return out;
  }

private:
  common::LatencyStats stats_;
  double last_ms_ = 0.0;
  double sum_ms_ = 0.0;
  uint64_t count_ = 0;
};

int64_t age_ms_int(int64_t now_ns, int64_t then_ns)
{
  if (then_ns <= 0 || now_ns <= then_ns) {
    return then_ns <= 0 ? 0 : 0;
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

  void observeVideoFrame(
    int64_t capture_ns, int64_t eis_done_ns, int64_t encode_submit_ns,
    int64_t encode_done_ns, int64_t send_ns)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    video_.frames++;
    capture_to_eis_.add(capture_ns, eis_done_ns);
    eis_to_encode_.add(eis_done_ns, encode_submit_ns);
    encode_.add(encode_submit_ns, encode_done_ns);
    encode_to_send_.add(encode_done_ns, send_ns);
  }

  void observeAudioPacket(
    int64_t capture_ns, int64_t encoded_ns, int64_t sent_ns, size_t bytes)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    audio_.packets_encoded++;
    audio_.packets_sent++;
    audio_.bytes_sent += bytes;
    audio_capture_to_encode_.add(capture_ns, encoded_ns);
    audio_encode_to_send_.add(encoded_ns, sent_ns);
  }

  void observeAudioRemotePacket(size_t bytes)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    audio_.packets_received++;
    audio_.bytes_received += bytes;
  }

  void noteRtpSent(MediaKind kind, size_t bytes)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    RtpCounters & counters = stream(kind).rtp;
    counters.packets_sent++;
    counters.bytes_sent += bytes;
  }

  void noteRtpReceived(MediaKind kind, size_t bytes)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    RtpCounters & counters = stream(kind).rtp;
    counters.packets_received++;
    counters.bytes_received += bytes;
  }

  void noteRtcpSent(MediaKind kind, RtcpKind rtcp_kind)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    RtcpCounters & counters = stream(kind).rtcp;
    counters.packets_sent++;
    counters.sr_sent += rtcp_kind == RtcpKind::kSr ? 1 : 0;
    counters.rr_sent += rtcp_kind == RtcpKind::kRr ? 1 : 0;
  }

  void noteRtcpReceived(MediaKind kind, RtcpKind rtcp_kind)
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

  void noteRtcpReport(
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

  StageLatencySummary summarize(const StageAccumulator & accumulator) const
  {
    return accumulator.summary();
  }

  mutable std::mutex mutex_;
  VideoLatencyStats video_;
  AudioLatencyStats audio_;
  StageAccumulator capture_to_eis_;
  StageAccumulator eis_to_encode_;
  StageAccumulator encode_;
  StageAccumulator encode_to_send_;
  StageAccumulator audio_capture_to_encode_;
  StageAccumulator audio_encode_to_send_;
  Streams video_streams_;
  Streams audio_streams_;
  AudioMediaState audio_media_;
  AiBranchMetrics ai_;
  BrowserE2eMetrics browser_e2e_;
  BrowserAudioE2eMetrics audio_browser_e2e_;
  ClockOffsetMetrics clock_;
  int64_t browser_e2e_last_ns_ = 0;
  int64_t audio_e2e_last_ns_ = 0;
  int64_t clock_last_ns_ = 0;
  bool quality_valid_ = false;
  int quality_level_ = 0;
  AdaptiveVideoParams quality_params_;
};

MediaStatsCollector::MediaStatsCollector()
: impl_(std::make_unique<Impl>())
{
}

MediaStatsCollector::~MediaStatsCollector() = default;

void MediaStatsCollector::observeVideoFrame(
  int64_t capture_ns, int64_t eis_done_ns, int64_t encode_submit_ns,
  int64_t encode_done_ns, int64_t send_ns, bool, size_t)
{
  impl_->observeVideoFrame(
    capture_ns, eis_done_ns, encode_submit_ns, encode_done_ns, send_ns);
}

void MediaStatsCollector::observeAudioPacket(
  int64_t capture_ns, int64_t encoded_ns, int64_t sent_ns, size_t bytes)
{
  impl_->observeAudioPacket(capture_ns, encoded_ns, sent_ns, bytes);
}

void MediaStatsCollector::observeAudioRemotePacket(size_t bytes)
{
  impl_->observeAudioRemotePacket(bytes);
}

void MediaStatsCollector::noteRtpSent(MediaKind kind, size_t bytes)
{
  impl_->noteRtpSent(kind, bytes);
}

void MediaStatsCollector::noteRtpReceived(MediaKind kind, size_t bytes)
{
  impl_->noteRtpReceived(kind, bytes);
}

void MediaStatsCollector::noteRtcpSent(MediaKind kind, RtcpKind rtcp_kind)
{
  impl_->noteRtcpSent(kind, rtcp_kind);
}

void MediaStatsCollector::noteRtcpReceived(MediaKind kind, RtcpKind rtcp_kind)
{
  impl_->noteRtcpReceived(kind, rtcp_kind);
}

void MediaStatsCollector::noteRtcpReport(
  MediaKind kind, double fraction_lost, uint32_t packets_lost,
  double jitter_ms)
{
  impl_->noteRtcpReport(kind, fraction_lost, packets_lost, jitter_ms);
}

void MediaStatsCollector::setBrowserE2e(
  const BrowserE2eMetrics & metrics, const BrowserAudioE2eMetrics & audio,
  int64_t now_ns)
{
  std::lock_guard<std::mutex> lock(impl_->mutex_);
  impl_->browser_e2e_ = metrics;
  impl_->browser_e2e_.valid = true;
  impl_->audio_browser_e2e_ = audio;
  impl_->browser_e2e_last_ns_ = now_ns;
  if (audio.valid) {
    impl_->audio_e2e_last_ns_ = now_ns;
  }
}

void MediaStatsCollector::setClockOffset(
  double offset_ms, double uncertainty_ms, uint64_t samples, int64_t now_ns)
{
  std::lock_guard<std::mutex> lock(impl_->mutex_);
  impl_->clock_.valid = true;
  impl_->clock_.offset_ms = offset_ms;
  impl_->clock_.uncertainty_ms = uncertainty_ms;
  impl_->clock_.samples = samples;
  impl_->clock_last_ns_ = now_ns;
}

void MediaStatsCollector::setQuality(
  int level, const AdaptiveVideoParams & params)
{
  std::lock_guard<std::mutex> lock(impl_->mutex_);
  impl_->quality_valid_ = true;
  impl_->quality_level_ = level;
  impl_->quality_params_ = params;
}

void MediaStatsCollector::setAudioMediaState(const AudioMediaState & state)
{
  std::lock_guard<std::mutex> lock(impl_->mutex_);
  impl_->audio_media_ = state;
}

void MediaStatsCollector::setAiBranchMetrics(const AiBranchMetrics & metrics)
{
  std::lock_guard<std::mutex> lock(impl_->mutex_);
  impl_->ai_ = metrics;
}

MediaStatsSnapshot MediaStatsCollector::snapshot(int64_t now_ns) const
{
  std::lock_guard<std::mutex> lock(impl_->mutex_);
  MediaStatsSnapshot out;
  out.now_mono_ns = now_ns;
  out.window_ms = 1000;
  out.quality_valid = impl_->quality_valid_;
  out.quality_level = impl_->quality_level_;
  out.quality_params = impl_->quality_params_;
  out.video = impl_->video_;
  out.video.capture_to_eis = impl_->capture_to_eis_.summary();
  out.video.eis_to_encode = impl_->eis_to_encode_.summary();
  out.video.encode = impl_->encode_.summary();
  out.video.encode_to_send = impl_->encode_to_send_.summary();
  out.audio = impl_->audio_;
  out.audio.capture_to_encode = impl_->audio_capture_to_encode_.summary();
  out.audio.encode_to_send = impl_->audio_encode_to_send_.summary();
  out.audio_media = impl_->audio_media_;
  out.ai = impl_->ai_;
  out.video_rtp = impl_->video_streams_.rtp;
  out.audio_rtp = impl_->audio_streams_.rtp;
  out.video_rtcp = impl_->video_streams_.rtcp;
  out.audio_rtcp = impl_->audio_streams_.rtcp;
  out.browser_e2e = impl_->browser_e2e_;
  if (out.browser_e2e.valid) {
    out.browser_e2e.age_ms = age_ms_int(now_ns, impl_->browser_e2e_last_ns_);
  }
  out.audio_browser_e2e = impl_->audio_browser_e2e_;
  out.clock = impl_->clock_;
  if (out.clock.valid) {
    out.clock.age_ms = age_ms_int(now_ns, impl_->clock_last_ns_);
  }
  out.audio_packets_sent = out.audio.packets_sent;
  out.audio_bytes_sent = out.audio.bytes_sent;
  out.audio_packets_received = out.audio.packets_received;
  out.audio_bytes_received = out.audio.bytes_received;
  return out;
}
}  // namespace robot_webrtc::av
