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

#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "robot_webrtc/av/frame/frame_meta.hpp"
#include "robot_webrtc/av/perception/degradation_ladder.hpp"
#include "robot_webrtc/av/perception/model_executor.hpp"
#include "robot_webrtc/common/time/clock.hpp"

namespace robot_webrtc::av
{
class FrameLease;

// Configuration for the AV node perception stage (ticket 19).  This struct is
// the single source of default values; the AV node derives its parameters
// from a default-constructed instance.
struct PerceptionStageConfig
{
  bool enabled = true;
  // Seg: YOLO26n-seg 640 letterbox FP16 baseline.  Depth: YOLO26n-depth 768
  // stretch FP16 baseline.  Paths point at the deployed model directory; the
  // AV node can override them from parameters.
  std::string seg_model_path =
    "/opt/robot_webrtc/current/models/yolo26n-seg-rk3588.rknn";
  std::string depth_model_path =
    "/opt/robot_webrtc/current/models/yolo26n-depth-640x480-int8.rknn";
  uint32_t seg_input_width = 640;
  uint32_t seg_input_height = 640;
  InputMode seg_input_mode = InputMode::kLetterbox;
  uint32_t depth_input_width = 640;
  uint32_t depth_input_height = 480;
  InputMode depth_input_mode = InputMode::kStretch;
  uint8_t letterbox_value = 114;
  // Per-worker RKNN core masks: "auto,auto", "0,1", "7,7", ...
  std::string seg_cores = "auto,auto";
  std::string depth_cores = "auto,auto";
  size_t seg_workers = 2;
  size_t depth_workers = 2;
  bool depth_enabled = true;
  // rknn_dup_context + zero-copy native outputs is broken on RKNN 2.3.2
  // (duplicate contexts do not write native outputs; WP0 evidence), so each
  // worker loads its own context by default.  Re-enable only after verifying
  // the dup contract for the target model.
  bool dup_context = false;
  std::vector<std::vector<int32_t>> seg_expected_output_dims;
  std::vector<std::vector<int32_t>> depth_expected_output_dims;

  // Bounded shared frame ring and same-frame join window.
  size_t ring_capacity = 4;
  size_t in_flight_window = 4;
  // max(2 x measured p95, 1000 ms) per the design note; configurable for
  // experiments and tests.
  int64_t join_timeout_ns = 1'000'000'000;
  // Results older than this (capture SOF -> join) are dropped and counted.
  int64_t result_ttl_ns = 300'000'000;
  // Scheduling / degradation ladder (10 Hz -> 5 Hz -> depth off -> AI off).
  DegradationConfig ladder;
  bool adaptive_enabled = true;
  // Bounded RGA concurrency across all workers (0 = one per worker, i.e. no
  // extra gate).  Two jobs may run concurrently on the two RGA3 cores; a
  // regression in video p95 falls back to 1 (serial).
  size_t max_rga_concurrency = 2;
  // Optional CPU affinity lists (empty = leave scheduling to the OS).  The
  // worker list is spread over seg then depth workers round-robin; control
  // covers dispatcher + joiner.  RK3588: CPUs 0-3 are A55, 4-7 are A76.
  std::vector<uint32_t> worker_cpus;
  std::vector<uint32_t> control_cpus;
};

struct PerceptionStageStats
{
  uint64_t frames_offered = 0;
  uint64_t inbox_replaced = 0;
  uint64_t retain_failed = 0;
  uint64_t stride_skipped = 0;
  uint64_t ring_full_drops = 0;
  uint64_t window_full_drops = 0;
  uint64_t stopped_drops = 0;
  uint64_t frames_dispatched = 0;
  uint64_t frames_joined = 0;
  uint64_t frames_published = 0;
  uint64_t seg_completed = 0;
  uint64_t seg_failed = 0;
  uint64_t depth_completed = 0;
  uint64_t depth_failed = 0;
  uint64_t seg_timeouts = 0;
  uint64_t depth_timeouts = 0;
  uint64_t join_timeouts = 0;
  uint64_t late_results = 0;
  uint64_t stale_results = 0;
  uint64_t dropped_on_stop = 0;
  uint64_t worker_errors = 0;
  uint64_t depth_disabled_frames = 0;
  uint32_t ring_capacity = 0;
  uint32_t ring_in_use = 0;
  uint32_t ring_peak_in_use = 0;
  uint32_t in_flight = 0;
  uint32_t in_flight_peak = 0;
  uint64_t degrade_level = 0;
  uint64_t degrade_escalations = 0;
  uint64_t degrade_recoveries = 0;
  uint32_t active_stride = 0;
  double current_fps = 0.0;
  int64_t last_frame_id = 0;
  int64_t last_submit_ts_mono_ns = 0;
  int64_t last_join_done_ts_mono_ns = 0;
  int64_t last_publish_ts_mono_ns = 0;
  double model_max_ms_p50 = 0.0;
  double model_max_ms_p95 = 0.0;
  double model_max_ms_p99 = 0.0;
  double model_max_ms_max = 0.0;
  double join_ms_p50 = 0.0;
  double join_ms_p95 = 0.0;
  double join_ms_p99 = 0.0;
  double join_ms_max = 0.0;
  double system_ms_p50 = 0.0;
  double system_ms_p95 = 0.0;
  double system_ms_p99 = 0.0;
  double system_ms_max = 0.0;
  double seg_prepare_ms_p50 = 0.0;
  double seg_prepare_ms_p95 = 0.0;
  double seg_prepare_ms_p99 = 0.0;
  double seg_run_ms_p50 = 0.0;
  double seg_run_ms_p95 = 0.0;
  double seg_run_ms_p99 = 0.0;
  double seg_run_ms_max = 0.0;
  double depth_prepare_ms_p50 = 0.0;
  double depth_prepare_ms_p95 = 0.0;
  double depth_prepare_ms_p99 = 0.0;
  double depth_run_ms_p50 = 0.0;
  double depth_run_ms_p95 = 0.0;
  double depth_run_ms_p99 = 0.0;
  double depth_run_ms_max = 0.0;
  // Actual sampled counts of each rolling stage window.
  uint64_t model_max_ms_count = 0;
  uint64_t join_ms_count = 0;
  uint64_t system_ms_count = 0;
  uint64_t seg_prepare_ms_count = 0;
  uint64_t seg_run_ms_count = 0;
  uint64_t depth_prepare_ms_count = 0;
  uint64_t depth_run_ms_count = 0;
};

// One joined same-frame result.  Raw seg/depth tensors are owned here and
// handed to the result sink (ticket 20 post-processing/av-perception).
struct PerceptionFrameResult
{
  FrameMeta meta;
  uint64_t frame_id = 0;
  int64_t capture_ts_mono_ns = 0;
  int64_t submit_ts_mono_ns = 0;
  int64_t join_done_ts_mono_ns = 0;
  bool depth_requested = false;
  bool seg_ok = false;
  bool depth_ok = false;
  bool depth_valid = false;
  std::string seg_error;
  std::string depth_error;
  RawModelOutput seg;
  RawModelOutput depth;
  InputTransform seg_transform;
  InputTransform depth_transform;
  uint32_t degrade_level = 0;
};

struct PerceptionStageStatus
{
  bool enabled = false;
  bool running = false;
  bool available = false;
  std::string error;
  std::string seg_backend;
  std::string depth_backend;
  std::string seg_model_path;
  std::string depth_model_path;
  uint32_t seg_workers = 0;
  uint32_t depth_workers = 0;
  bool manual_hold = false;
  PerceptionStageStats stats;
};

bool validate_perception_stage_config(
  PerceptionStageConfig & config, std::string & error);

// CPU affinity list helper: comma-separated CPU ids (0..1023).  parse_cpu_list
// rejects trailing garbage and out-of-range ids; the AV node feeds
// format_cpu_list(config default) into declare_parameter so defaults stay in
// PerceptionStageConfig.
std::string format_cpu_list(const std::vector<uint32_t> & cpus);
bool parse_cpu_list(const std::string & text, std::vector<uint32_t> & out, std::string & error);

// ROS-free AV perception stage (ticket 19): bounded inbox -> stride
// dispatcher -> AI-owned shared frame ring -> independent seg/depth worker
// pools (one RKNN context per worker) -> same-frame join -> result sink.
// offer() is the EIS consumer entry point and never blocks on inference.
class PerceptionStage
{
public:
  using ResultSink = std::function<void (PerceptionFrameResult &&, int64_t now_ns)>;

  explicit PerceptionStage(
    PerceptionStageConfig config,
    common::NowFn now_fn = common::monotonic_now_ns);
  ~PerceptionStage();
  PerceptionStage(const PerceptionStage &) = delete;
  PerceptionStage & operator=(const PerceptionStage &) = delete;

  // Test/deployment seams; set before start().
  void set_executor_factory(ModelExecutorFactory factory);
  void set_result_sink(ResultSink sink);

  // Validate and normalise the configuration; start() calls it if needed.
  bool configure(std::string & error);
  bool start(std::string & error);
  void stop();
  bool running() const;

  // EIS consumer entry point; retains a lease into a single latest-frame
  // inbox (replacing any unconsumed frame) and never waits for AI.
  void offer(const FrameLease & lease, int64_t now_ns);

  PerceptionStageStats stats() const;
  PerceptionStageStatus status(int64_t now_ns) const;
  // Ticket 22 manual degradation controls: hold|retry|auto.
  bool apply_manual_action(const std::string & action, std::string & error);

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
}  // namespace robot_webrtc::av
