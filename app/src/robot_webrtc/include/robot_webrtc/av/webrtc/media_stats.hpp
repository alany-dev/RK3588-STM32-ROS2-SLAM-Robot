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
#pragma once

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "robot_webrtc/av/audio/audio_types.hpp"
#include "robot_webrtc/av/webrtc/adaptive_quality.hpp"

namespace robot_webrtc::av
{
// Rolling latency summary (milliseconds) over the collector's bounded window.
struct StageLatencySummary
{
  uint64_t count = 0;
  double last_ms = 0.0;
  double mean_ms = 0.0;
  double p50_ms = 0.0;
  double p95_ms = 0.0;
  double p99_ms = 0.0;
};

struct VideoLatencyStats
{
  StageLatencySummary capture_to_eis;
  StageLatencySummary eis_to_encode;
  StageLatencySummary encode;
  // encode_done -> track->sendFrame() returned (queue wait + send call).
  StageLatencySummary encode_to_send;
  // Sub-segments of encode_to_send: encode_done -> send call start (viewer
  // queue wait) and the track->sendFrame() call duration itself.
  StageLatencySummary send_queue;
  StageLatencySummary send;
  uint64_t frames = 0;
  uint64_t keyframes = 0;
  uint64_t bytes = 0;
};

// One recent AV video frame for the 1 Hz frame table (ticket 14/21).  All
// timestamps are robot CLOCK_MONOTONIC nanoseconds; 0 means the stage was not
// reached and is rendered as null in JSON.
struct VideoFrameDetail
{
  uint64_t frame_id = 0;
  uint32_t rtp_timestamp = 0;
  int64_t capture_ts_mono_ns = 0;
  int64_t eis_done_ts_mono_ns = 0;
  int64_t encode_submit_ts_mono_ns = 0;
  int64_t encode_done_ts_mono_ns = 0;
  int64_t send_ts_mono_ns = 0;
  int64_t send_done_ts_mono_ns = 0;
  bool keyframe = false;
  uint64_t bytes = 0;
};

struct AudioLatencyStats
{
  StageLatencySummary capture_to_encode;
  StageLatencySummary encode_to_send;
  uint64_t packets_encoded = 0;
  uint64_t packets_sent = 0;
  uint64_t bytes_sent = 0;
  uint64_t packets_received = 0;
  uint64_t bytes_received = 0;
};

// AI branch segment timings. available=false keeps the keys present with zero
// values until the perception stage (tickets 19/20/21) reports them.  These
// are deliberately separate from video/audio/control latency: AI backpressure
// or slow inference never changes the video e2e meaning.
struct AiBranchMetrics
{
  bool available = false;
  uint64_t frames = 0;
  uint64_t frames_dropped_ttl = 0;
  StageLatencySummary dispatch_wait;
  StageLatencySummary seg_prepare;
  StageLatencySummary seg;
  StageLatencySummary depth_prepare;
  StageLatencySummary depth;
  StageLatencySummary join_wait;
  StageLatencySummary postprocess;
  StageLatencySummary tracking;
  StageLatencySummary fusion;
  StageLatencySummary compensation;
  StageLatencySummary publish;
  StageLatencySummary total;
};

struct RtpCounters
{
  uint64_t packets_sent = 0;
  uint64_t bytes_sent = 0;
  uint64_t packets_received = 0;
  uint64_t bytes_received = 0;
};

struct RtcpCounters
{
  uint64_t packets_sent = 0;
  uint64_t packets_received = 0;
  uint64_t sr_sent = 0;
  uint64_t sr_received = 0;
  uint64_t rr_sent = 0;
  uint64_t rr_received = 0;
  uint64_t nack_received = 0;
  uint64_t pli_received = 0;
  uint64_t fir_received = 0;
  uint64_t remb_received = 0;
  bool report_valid = false;
  double last_fraction_lost = 0.0;
  uint32_t last_packets_lost = 0;
  double last_jitter_ms = 0.0;
};

// Latest browser e2e_report (video statistics from RTCPeerConnection.getStats
// plus optional browser-side audio e2e fields).
struct BrowserE2eMetrics
{
  bool valid = false;
  std::string session_id;
  uint64_t report_count = 0;
  int64_t age_ms = 0;
  double jitter_buffer_ms = 0.0;
  double decode_ms = 0.0;
  double video_buffer_ms = 0.0;
  double total_playback_ms = 0.0;
  double rtt_ms = 0.0;
  double packet_loss = 0.0;
  double fps = 0.0;
  uint64_t frames_decoded = 0;
  uint64_t frames_dropped = 0;
  uint64_t frame_drop_delta = 0;
  // capture SOF -> rVFC expectedDisplayTime over the rolling window, computed
  // from the samples reported by the browser (not from getStats totals).
  StageLatencySummary e2e;
};

// Browser-reported audio playback observations (optional "audio" object on
// e2e_report): robot mic/capture -> browser playout.
struct BrowserAudioE2eMetrics
{
  bool valid = false;
  double e2e_ms = 0.0;
  double jitter_buffer_ms = 0.0;
  double decode_ms = 0.0;
  double playout_ms = 0.0;
  double fps = 0.0;
  uint64_t packets_received = 0;
  uint64_t packets_lost = 0;
};

// Browser clock offset estimate (robot_mono - browser_perf). Computed by the
// browser from av-control ping/pong and reported back in e2e_report.
struct ClockOffsetMetrics
{
  bool valid = false;
  double offset_ms = 0.0;
  double uncertainty_ms = 0.0;
  uint64_t samples = 0;
  int64_t age_ms = 0;
};

struct MediaStatsSnapshot
{
  int64_t now_mono_ns = 0;
  // Rolling window used by every stage summary (milliseconds).
  int64_t window_ms = 5000;
  bool quality_valid = false;
  int quality_level = 0;
  AdaptiveVideoParams quality_params;
  VideoLatencyStats video;
  AudioLatencyStats audio;
  AudioMediaState audio_media;
  AiBranchMetrics ai;
  RtpCounters video_rtp;
  RtpCounters audio_rtp;
  RtcpCounters video_rtcp;
  RtcpCounters audio_rtcp;
  BrowserE2eMetrics browser_e2e;
  BrowserAudioE2eMetrics audio_browser_e2e;
  ClockOffsetMetrics clock;
  // Most recent 30 AV video frames (oldest first).
  std::vector<VideoFrameDetail> frames;
  uint64_t audio_packets_sent = 0;
  uint64_t audio_bytes_sent = 0;
  uint64_t audio_packets_received = 0;
  uint64_t audio_bytes_received = 0;
};

enum class MediaKind
{
  kVideo,
  kAudio,
};

enum class RtcpKind
{
  kSr,
  kRr,
  kNack,
  kPli,
  kFir,
  kRemb,
  kOther,
};

// Thread-safe, ROS-free aggregator for media observability. The session and
// bridge feed observations from their own threads; snapshots are safe to take
// from the bridge poll loop.
class MediaStatsCollector
{
public:
  MediaStatsCollector();
  ~MediaStatsCollector();
  MediaStatsCollector(const MediaStatsCollector &) = delete;
  MediaStatsCollector & operator=(const MediaStatsCollector &) = delete;

  // Frame timestamps are CLOCK_MONOTONIC nanoseconds; 0 means "stage not
  // reached" and is ignored rather than producing a bogus latency.
  void observe_video_frame(
    int64_t capture_ns, int64_t eis_done_ns, int64_t encode_submit_ns,
    int64_t encode_done_ns, int64_t send_ns, bool keyframe, size_t bytes,
    uint64_t frame_id = 0, uint32_t rtp_timestamp = 0,
    int64_t send_done_ns = 0);
  void observe_audio_packet(
    int64_t capture_ns, int64_t encoded_ns, int64_t sent_ns, size_t bytes);
  void observe_audio_remote_packet(size_t bytes);

  void note_rtp_sent(MediaKind kind, size_t bytes);
  void note_rtp_received(MediaKind kind, size_t bytes);
  void note_rtcp_sent(MediaKind kind, RtcpKind rtcp_kind);
  void note_rtcp_received(MediaKind kind, RtcpKind rtcp_kind);
  void note_rtcp_report(
    MediaKind kind, double fraction_lost, uint32_t packets_lost,
    double jitter_ms);

  void set_browser_e2e(
    const BrowserE2eMetrics & metrics, const BrowserAudioE2eMetrics & audio,
    int64_t now_ns);
  // Feeds one browser-computed capture->expectedDisplayTime sample (ms).
  // Non-finite or out-of-range samples are ignored.
  void observe_browser_e2e(double e2e_ms, int64_t now_ns);
  void set_clock_offset(
    double offset_ms, double uncertainty_ms, uint64_t samples, int64_t now_ns);
  void set_quality(int level, const AdaptiveVideoParams & params);
  void set_audio_media_state(const AudioMediaState & state);
  void set_ai_branch_metrics(const AiBranchMetrics & metrics);

  MediaStatsSnapshot snapshot(int64_t now_ns) const;

private:
  class Impl;
  std::unique_ptr<Impl> impl_;
};
}  // namespace robot_webrtc::av
