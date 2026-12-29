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
#include <cstdint>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "robot_webrtc/av/eis/eis_calibration.hpp"
#include "robot_webrtc/av/eis/eis_controller.hpp"
#include "robot_webrtc/av/eis/eis_stabilizer.hpp"
#include "robot_webrtc/av/eis/eis_warp_backend.hpp"
#include "robot_webrtc/av/eis/imu_reader.hpp"
#include "robot_webrtc/av/frame/dma_buffer.hpp"
#include "robot_webrtc/av/frame/frame_pool.hpp"
#include "robot_webrtc/common/time/clock.hpp"

namespace robot_webrtc::av
{
struct EisStageConfig
{
  bool enabled = true;
  std::string calibration_file;
  std::string dma_heap = "/dev/dma_heap/cma";
  // Sized for the encode + AI inbox + EIS dispatch holds (ticket 19): a slow
  // perception branch must never exhaust the stabilized output pool.
  size_t output_buffers = 6;
  double min_imu_rate_hz = 200.0;
  int64_t imu_timeout_ns = 200'000'000;
  int64_t imu_max_sample_gap_ns = 20'000'000;
  int64_t imu_reopen_interval_ns = 1'000'000'000;
  std::string imu_device = "/dev/i2c-3";
  uint8_t imu_address = 0x68;
  uint8_t imu_gyro_fsr = 1;
  uint8_t imu_dlpf = 3;
  uint8_t imu_rate_div = 0;
  int64_t recovery_stable_ns = 2'000'000'000;
  int64_t gpu_retry_ns = 30'000'000'000LL;
  int64_t calibration_reload_ns = 5'000'000'000;
  double stabilization_tau_s = 0.5;
  uint32_t warp_rows = 9;
  int64_t lookahead_frames = 0;
  bool gpu_enabled = true;
  std::string gpu_device = "/dev/dri/renderD128";
  int64_t output_watchdog_ns = 500'000'000;
  int64_t warp_budget_ns = 33'000'000;
};

struct EisStageStats
{
  uint64_t frames_offered = 0;
  uint64_t frames_processed = 0;
  uint64_t frames_bypass = 0;
  uint64_t frames_active = 0;
  uint64_t dropped_backpressure = 0;
  uint64_t dropped_output_pool = 0;
  uint64_t plan_failures = 0;
  uint64_t warp_failures = 0;
  uint64_t gpu_init_attempts = 0;
  uint64_t gpu_init_failures = 0;
  uint64_t calibration_reloads = 0;
  uint64_t transitions_to_active = 0;
  uint64_t transitions_to_bypass = 0;
  uint64_t over_budget_frames = 0;
  int64_t warp_ns_last = 0;
  int64_t warp_ns_max = 0;
  double warp_ms_p50 = 0.0;
  double warp_ms_p95 = 0.0;
};

struct EisStageStatus
{
  EisControllerStatus controller;
  bool calibration_loaded = false;
  bool calibration_complete = false;
  std::string calibration_version;
  std::vector<std::string> calibration_missing_fields;
  std::string calibration_error;
  bool gpu_enabled = true;
  bool gpu_available = false;
  std::string gpu_error;
  std::string gpu_backend;
  int64_t lookahead_frames = 0;
  uint32_t output_width = 0;
  uint32_t output_height = 0;
  CropRect source_crop;
  FrameMeta last_meta;
  bool last_frame_stabilized = false;
  std::string last_frame_reason;
  ImuHealth imu;
  bool output_ready = false;
  std::string output_error;
  bool manual_hold = false;
};

// Stabilization stage between capture and every downstream consumer
// (encoder, AI, debug).  The capture thread only calls offer(): the worker
// thread either warps the latest raw frame into a stabilized NV12 buffer or
// forwards the raw lease unchanged when EIS is bypassed.  Frame identity
// (frame_id, sequence, capture timestamp) is preserved across both paths.
class EisStage
{
public:
  using FrameConsumer = std::function<void (const FrameLease &, int64_t now_ns)>;

  explicit EisStage(
    EisStageConfig config,
    common::NowFn now_fn = common::monotonic_now_ns);
  ~EisStage();
  EisStage(const EisStage &) = delete;
  EisStage & operator=(const EisStage &) = delete;

  // Test seams, call before start().
  void set_imu_source(std::unique_ptr<ImuSource> source);
  void set_warp_backend(std::unique_ptr<WarpBackend> backend);

  bool configure(std::string & error);
  bool start(std::string & error);
  void stop();

  // Capture consumer entry point; non-blocking, retains at most one pending
  // raw lease (the previous pending frame is released and counted).
  void offer(const FrameLease & lease, int64_t now_ns);
  void add_consumer(const FrameConsumer & consumer);

  // Worker step and deterministic test seam.
  bool process_pending(int64_t now_ns);
  bool process_once(const FrameLease & raw_lease, int64_t now_ns);
  bool poll_imu_once(int64_t now_ns);
  EisDecision tick(int64_t now_ns);

  EisStageStats stats() const;
  EisStageStatus status(int64_t now_ns) const;
  FramePoolStats output_pool_stats() const;
  ImuReader * imu_reader() const {return imu_reader_.get();}
  // Ticket 22 manual degradation controls: hold|retry|auto.
  bool apply_manual_action(const std::string & action, std::string & error);

private:
  struct Buffers
  {
    std::vector<DmaHeapBuffer> dma;
    std::vector<std::vector<uint8_t>> host;
  };

  void loop();
  void reset_imu_reader(std::unique_ptr<ImuSource> source);
  EisBypassReason classify_calibration(
    const EisCalibrationLoad & load, std::string & error) const;
  bool setup_output_resources(
    const EisCalibration & calibration, std::string & error);
  void drop_output_resources();
  void reload_calibration_if_due(int64_t now_ns);
  void retry_gpu_if_due(int64_t now_ns);
  void dispatch(const FrameLease & lease, int64_t now_ns);
  void record_bypass(const std::string & reason, const FrameMeta & meta);
  void record_active(const FrameMeta & meta, int64_t warp_ns);

  EisStageConfig config_;
  common::NowFn now_fn_;

  // Owned resources used only by the worker/test thread.
  std::unique_ptr<ImuReader> imu_reader_;
  std::unique_ptr<WarpBackend> backend_;
  std::unique_ptr<FramePool> output_pool_;
  Buffers output_buffers_;
  std::unique_ptr<EisStabilizer> stabilizer_;

  // Guarded state visible to status().
  mutable std::mutex state_mutex_;
  EisController controller_;
  EisCalibrationLoad calibration_load_;
  bool calibration_ready_ = false;
  EisBypassReason calibration_reason_ = EisBypassReason::kCalibrationFileMissing;
  bool output_ready_ = false;
  std::string output_error_;
  uint32_t output_width_ = 0;
  uint32_t output_height_ = 0;
  CropRect source_crop_;
  bool gpu_available_ = false;
  EisBypassReason gpu_reason_ = EisBypassReason::kGpuInitFailed;
  std::string gpu_error_ = "not initialized";
  std::string gpu_backend_name_ = "none";
  int64_t last_gpu_attempt_ns_ = 0;
  int64_t last_calibration_reload_ns_ = 0;

  mutable std::mutex stats_mutex_;
  EisStageStats stats_;
  std::deque<int64_t> recent_warp_ns_;
  FrameMeta last_meta_;
  bool last_frame_stabilized_ = false;
  std::string last_frame_reason_;

  mutable std::mutex pending_mutex_;
  FrameLease pending_;

  mutable std::mutex consumers_mutex_;
  std::vector<FrameConsumer> consumers_;

  mutable std::mutex output_mutex_;

  std::atomic<bool> running_{false};
  std::atomic<bool> manual_hold_{false};
  std::atomic<bool> manual_retry_requested_{false};
  std::atomic<bool> auto_requested_{false};
  std::thread worker_thread_;
};
}  // namespace robot_webrtc::av
