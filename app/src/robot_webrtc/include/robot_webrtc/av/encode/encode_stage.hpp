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
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
// AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
// THE SOFTWARE.
#pragma once

#include <atomic>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "robot_webrtc/av/encode/encoded_frame_queue.hpp"
#include "robot_webrtc/av/encode/video_encoder.hpp"
#include "robot_webrtc/av/encode/video_scaler.hpp"
#include "robot_webrtc/av/frame/frame_pool.hpp"
#include "robot_webrtc/common/fallback/degradation.hpp"
#include "robot_webrtc/common/metrics/latency_stats.hpp"
#include "robot_webrtc/common/time/clock.hpp"

namespace robot_webrtc::av
{
struct EncodeStageConfig
{
  VideoEncoderConfig encoder;
  bool enabled = true;
  // Bounded input queue between capture/EIS and the encoder thread.  When the
  // encoder falls behind, the oldest pending frame is dropped, an IDR is
  // requested and the capture path never waits.
  size_t max_pending_frames = 2;
  // Default byte budget for each output (viewer) send queue.
  size_t max_queue_bytes = 4 * 1024 * 1024;
  // Ticket 22 fallback: when MPP fails (init failure, encode timeout or
  // consecutive put failures) switch to the software libx264 encoder at one
  // of the bounded profiles (768x432@15 2 Mbps, 640x360@20 1.5 Mbps).
  bool fallback_enabled = true;
  std::function<std::unique_ptr<VideoEncoder>(std::string &)> primary_encoder_factory;
  std::function<std::unique_ptr<VideoEncoder>(std::string &)> fallback_encoder_factory;
  std::vector<VideoEncoderConfig> software_profiles;
  int primary_failure_threshold = 3;
  int64_t primary_encode_timeout_ns = 1'000'000'000LL;
  double software_degrade_p95_ms = 40.0;
  common::FallbackConfig recovery;
};

struct EncodeOutputStatus
{
  uint64_t id = 0;
  std::string name;
  EncodedQueueStats queue;
  uint64_t skipped_before_keyframe = 0;
};

struct EncodeStageStats
{
  uint64_t frames_offered = 0;
  uint64_t frames_submitted = 0;
  uint64_t frames_encoded = 0;
  uint64_t frames_dropped_input = 0;
  uint64_t frames_dropped_on_stop = 0;
  uint64_t put_failures = 0;
  uint64_t access_units = 0;
  uint64_t keyframes = 0;
  uint64_t bytes_out = 0;
  uint64_t keyframe_requests = 0;
  uint64_t idr_requests_applied = 0;
  uint64_t reconfigures = 0;
  uint64_t scale_failures = 0;
  uint64_t input_queue_depth = 0;
  uint64_t input_queue_max_depth = 0;
  uint64_t pending_submit_depth = 0;
  uint64_t encoder_in_flight = 0;
  double latency_ms_last = 0.0;
  double latency_ms_p50 = 0.0;
  double latency_ms_p95 = 0.0;
  double latency_ms_max = 0.0;
  uint64_t last_frame_id = 0;
  bool last_keyframe = false;
  int64_t last_done_ts_mono_ns = 0;
  std::vector<EncodeOutputStatus> outputs;
};

struct EncodeStageStatus
{
  bool enabled = false;
  bool running = false;
  bool available = false;
  bool scaler_available = false;
  std::string scaler_name;
  std::string encoder_name;
  std::string error;
  VideoEncoderConfig config;
  uint32_t width = 0;
  uint32_t height = 0;
  EncodeStageStats stats;
  VideoEncoderStats encoder;
  bool fallback_active = false;
  bool manual_hold = false;
  std::string primary_error;
  int software_profile_index = 0;
  uint64_t fallback_switches = 0;
  uint64_t primary_recoveries = 0;
  uint64_t primary_probe_successes = 0;
  uint64_t primary_probe_failures = 0;
  // RGA/CPU scaler health (ticket 22).
  bool scaler_hardware_active = false;
  bool scaler_fallback = false;
  bool scaler_manual_hold = false;
  std::string scaler_error;
};

struct EncodeOutput
{
  uint64_t id = 0;
  std::string name;
  std::shared_ptr<EncodedFrameQueue> queue;
};

// ROS-free encode pipeline: consumes FrameLease frames from the EIS/capture
// output, encodes them asynchronously, and fans complete access units out to
// per-viewer bounded queues.  offer() is the capture-facing entry point and
// never blocks; all encoder access happens on one worker thread.
class EncodeStage
{
public:
  EncodeStage(
    EncodeStageConfig config, std::unique_ptr<VideoEncoder> encoder,
    common::NowFn now_fn = common::monotonic_now_ns,
    std::unique_ptr<VideoScaler> scaler = nullptr);
  EncodeStage(
    EncodeStageConfig config,
    std::function<std::unique_ptr<VideoEncoder>(std::string &)> primary_factory,
    std::function<std::unique_ptr<VideoEncoder>(std::string &)> fallback_factory,
    common::NowFn now_fn = common::monotonic_now_ns,
    std::unique_ptr<VideoScaler> scaler = nullptr);
  ~EncodeStage();
  EncodeStage(const EncodeStage &) = delete;
  EncodeStage & operator=(const EncodeStage &) = delete;

  bool start(std::string & error);
  void stop();
  bool running() const {return running_.load();}

  // Capture/EIS consumer entry point; retains the lease and never blocks.
  void offer(const FrameLease & lease, int64_t now_ns);

  // Request an IDR on the next encoded frame (PLI, new viewer, dropped input).
  void requestKeyframe();

  // Replace encoder settings between frames; applied on the worker thread and
  // triggers an IDR.  Safe to call from any thread.
  void requestReconfigure(const VideoEncoderConfig & config);

  // Register/remove a destination send queue.  Registering a new output
  // requests an IDR and suppresses non-key access units for that output until
  // the keyframe arrives, so its first queued frame is always decodable.
  EncodeOutput addOutput(const std::string & name, size_t max_queue_bytes = 0);
  void removeOutput(uint64_t id);

  EncodeStageStats stats() const;
  EncodeStageStatus status() const;

  // Manual degradation controls for the encoder (mpp) or scaler (rga).
  // action is "hold", "retry" or "auto".
  bool apply_manual_action(
    const std::string & action, const std::string & service, std::string & error);
  // Acceptance-only fault injection: force the running primary encoder into
  // the software fallback on the worker thread (used by the AV node's
  // fault_injection_enabled debug topic; normal deployments never call it).
  void force_primary_failure(const std::string & error);
  void force_scaler_failure(const std::string & error);

private:
  struct PendingFrame
  {
    FrameLease lease;
    int64_t offer_ts_mono_ns = 0;
  };

  struct PendingSubmit
  {
    uint64_t frame_id = 0;
    int64_t offer_ts_mono_ns = 0;
    int64_t submit_ts_mono_ns = 0;
    FrameMeta meta;
  };

  struct OutputEntry
  {
    uint64_t id = 0;
    std::string name;
    std::shared_ptr<EncodedFrameQueue> queue;
    bool waiting_for_keyframe = true;
    uint64_t skipped_before_keyframe = 0;
  };

  void loop();
  void drainEncoder();
  bool applyPendingReconfigure();
  void submitFrame(PendingFrame frame);
  void dispatchAccessUnit(VideoAccessUnit unit);
  void target_geometry(
    const FrameLease & lease, uint32_t & width, uint32_t & height) const;
  bool initEncoders(std::string & error);
  bool openFallbackEncoder(std::string & error);
  void switchToFallback(const std::string & error);
  void pollProbeCandidate(int64_t now_ns);
  void recordProbeSuccess(int64_t now_ns);
  void recordProbeFailure(int64_t now_ns, const std::string & error);
  bool commitPrimary(std::string & error);
  void applyControlFlags(int64_t now_ns);
  void maybeDegradeSoftwareProfile(int64_t now_ns);
  void closeProbeCandidate();

  struct ProbeCandidate
  {
    std::unique_ptr<VideoEncoder> encoder;
    int64_t submit_ns = 0;
    VideoEncoderConfig config;
  };

  EncodeStageConfig config_;
  std::unique_ptr<VideoEncoder> encoder_;
  std::unique_ptr<VideoScaler> scaler_;
  common::NowFn now_fn_;
  std::vector<VideoEncoderConfig> software_profiles_;
  bool encoder_from_factory_ = false;

  std::atomic<bool> running_{false};
  bool started_ = false;

  // Cross-thread degradation state (guarded by state_mutex_).
  mutable std::mutex state_mutex_;
  bool fallback_active_ = false;
  bool manual_hold_ = false;
  bool manual_retry_requested_ = false;
  bool auto_requested_ = false;
  bool force_primary_failure_requested_ = false;
  std::string force_primary_failure_error_;
  bool probe_waiting_ = false;
  bool manual_retry_active_ = false;
  std::string primary_error_;
  int software_profile_index_ = 0;
  uint64_t fallback_switches_ = 0;
  uint64_t primary_recoveries_ = 0;
  uint64_t primary_probe_successes_ = 0;
  uint64_t primary_probe_failures_ = 0;
  int primary_failure_streak_ = 0;
  int probe_healthy_count_ = 0;
  int64_t last_probe_healthy_ns_ = 0;
  int64_t next_probe_ns_ = 0;
  int64_t probe_backoff_ns_ = 30'000'000'000LL;
  ProbeCandidate probe_candidate_;
  int64_t software_window_start_ns_ = 0;
  std::deque<double> software_window_latency_ms_;

  mutable std::mutex input_mutex_;
  std::condition_variable input_cv_;
  std::deque<PendingFrame> pending_frames_;
  uint64_t input_queue_max_depth_ = 0;
  std::atomic<bool> keyframe_request_pending_{false};

  mutable std::mutex reconfigure_mutex_;
  bool reconfigure_pending_ = false;
  VideoEncoderConfig pending_config_;

  // Worker-thread only state.  pending_submits_ mirrors frames submitted to
  // the encoder but not yet returned as access units (FIFO order).
  std::deque<PendingSubmit> pending_submits_;
  std::atomic<uint64_t> pending_submit_depth_{0};
  uint32_t submitted_width_ = 0;
  uint32_t submitted_height_ = 0;
  bool has_submitted_geometry_ = false;

  mutable std::mutex stats_mutex_;
  EncodeStageStats stats_;
  common::LatencyStats latency_stats_;
  VideoEncoderConfig active_config_;

  mutable std::mutex outputs_mutex_;
  uint64_t next_output_id_ = 1;
  std::vector<OutputEntry> outputs_;

  mutable std::mutex error_mutex_;
  std::string last_error_;

  std::thread worker_thread_;
};
}  // namespace robot_webrtc::av
