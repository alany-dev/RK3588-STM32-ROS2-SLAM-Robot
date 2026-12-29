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
#include "robot_webrtc/av/eis/eis_stage.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <utility>

namespace robot_webrtc::av
{
namespace
{
double percentile(std::vector<int64_t> values, double fraction)
{
  if (values.empty()) {
    return 0.0;
  }
  std::sort(values.begin(), values.end());
  const size_t index = std::min(
    values.size() - 1,
    static_cast<size_t>(std::floor(fraction * static_cast<double>(values.size() - 1))));
  return static_cast<double>(values[index]) / 1e6;
}

std::string reason_text(EisBypassReason reason)
{
  return std::string(eis_bypass_reason_name(reason));
}
}  // namespace

EisStage::EisStage(EisStageConfig config, common::NowFn now_fn)
: config_(std::move(config)), now_fn_(std::move(now_fn))
{
  if (!now_fn_) {
    now_fn_ = common::monotonic_now_ns;
  }
  config_.output_buffers = std::clamp<size_t>(config_.output_buffers, 1, 16);
  config_.warp_rows = std::clamp<uint32_t>(config_.warp_rows, 1, kMaxEisWarpRows);
  config_.lookahead_frames = 0;
  config_.recovery_stable_ns = std::max<int64_t>(0, config_.recovery_stable_ns);
  config_.gpu_retry_ns = std::max<int64_t>(0, config_.gpu_retry_ns);
  config_.calibration_reload_ns = std::max<int64_t>(0, config_.calibration_reload_ns);
  config_.output_watchdog_ns = std::max<int64_t>(1'000'000, config_.output_watchdog_ns);
  config_.warp_budget_ns = std::max<int64_t>(1, config_.warp_budget_ns);

  auto source = std::make_unique<Mpu6050I2cSource>(
    Mpu6050I2cSource::Config{
      config_.imu_device, config_.imu_address, config_.imu_gyro_fsr,
      config_.imu_dlpf, config_.imu_rate_div},
    now_fn_);
  reset_imu_reader(std::move(source));
  if (config_.gpu_enabled) {
    backend_ = make_gpu_eis_warp_backend(config_.gpu_device);
    gpu_backend_name_ = backend_ ? backend_->name() : "none";
    gpu_error_ = "not initialized";
  } else {
    gpu_backend_name_ = "disabled";
    gpu_error_ = "gpu disabled by parameter";
    gpu_reason_ = EisBypassReason::kGpuUnavailable;
  }
  controller_.configure(EisControllerConfig{}, now_fn_());
}

EisStage::~EisStage()
{
  stop();
  if (backend_) {
    backend_->shutdown();
  }
  drop_output_resources();
}

void EisStage::reset_imu_reader(std::unique_ptr<ImuSource> source)
{
  if (imu_reader_ && imu_reader_->running()) {
    imu_reader_->stop();
  }
  ImuReader::Config imu_config;
  imu_config.address = config_.imu_address;
  imu_config.gyro_fsr = config_.imu_gyro_fsr;
  imu_config.dlpf = config_.imu_dlpf;
  imu_config.sample_rate_div = config_.imu_rate_div;
  imu_config.min_rate_hz = config_.min_imu_rate_hz;
  imu_config.dropout_timeout_ns = config_.imu_timeout_ns;
  imu_config.reopen_interval_ns = config_.imu_reopen_interval_ns;
  imu_reader_ = std::make_unique<ImuReader>(std::move(source), imu_config, now_fn_);
}

void EisStage::set_imu_source(std::unique_ptr<ImuSource> source)
{
  reset_imu_reader(std::move(source));
}

void EisStage::set_warp_backend(std::unique_ptr<WarpBackend> backend)
{
  if (running_.load()) {
    return;
  }
  if (backend_) {
    backend_->shutdown();
  }
  backend_ = std::move(backend);
  gpu_backend_name_ = backend_ ? backend_->name() : "none";
  std::lock_guard<std::mutex> lock(state_mutex_);
  gpu_available_ = false;
  gpu_reason_ = backend_ && config_.gpu_enabled ?
    EisBypassReason::kGpuInitFailed : EisBypassReason::kGpuUnavailable;
  gpu_error_ = backend_ ? "not initialized" : "no warp backend";
  last_gpu_attempt_ns_ = 0;
}

EisBypassReason EisStage::classify_calibration(
  const EisCalibrationLoad & load, std::string & error) const
{
  error = load.error;
  if (!load.file_loaded) {
    return EisBypassReason::kCalibrationFileMissing;
  }
  if (!load.error.empty()) {
    return EisBypassReason::kCalibrationInvalid;
  }
  if (!load.complete) {
    return EisBypassReason::kCalibrationIncomplete;
  }
  return EisBypassReason::kNone;
}

bool EisStage::setup_output_resources(
  const EisCalibration & calibration, std::string & error)
{
  const uint32_t width = calibration.stabilized_width;
  const uint32_t height = calibration.stabilized_height;
  if (width == 0 || height == 0 || (width % 2) != 0 || (height % 2) != 0) {
    error = "invalid stabilized output geometry";
    std::lock_guard<std::mutex> lock(state_mutex_);
    output_ready_ = false;
    output_error_ = error;
    return false;
  }
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (output_ready_ && output_width_ == width && output_height_ == height) {
      return true;
    }
  }
  const uint32_t stride = width;
  const uint32_t aligned_height = (height + 15u) & ~15u;
  const size_t uv_offset = static_cast<size_t>(stride) * aligned_height;
  const size_t bytes = uv_offset * 3 / 2;
  auto pool = std::make_unique<FramePool>(
    config_.output_buffers, "stabilized", config_.output_watchdog_ns);
  Buffers buffers;
  if (!config_.dma_heap.empty()) {
    buffers.dma.reserve(config_.output_buffers);
    for (size_t slot = 0; slot < config_.output_buffers; ++slot) {
      DmaHeapBuffer buffer;
      std::string alloc_error;
      if (!buffer.allocate(config_.dma_heap, bytes, alloc_error)) {
        error = "stabilized buffer allocate failed: " + alloc_error;
        std::lock_guard<std::mutex> lock(state_mutex_);
        output_ready_ = false;
        output_error_ = error;
        return false;
      }
      pool->set_buffer(
        static_cast<uint32_t>(slot), buffer.fd(), buffer.data(), buffer.length());
      buffers.dma.push_back(std::move(buffer));
    }
  } else {
    buffers.host.resize(config_.output_buffers);
    for (size_t slot = 0; slot < config_.output_buffers; ++slot) {
      buffers.host[slot].assign(bytes, 0);
      pool->set_buffer(
        static_cast<uint32_t>(slot), -1, buffers.host[slot].data(),
        buffers.host[slot].size());
    }
  }
  {
    std::lock_guard<std::mutex> lock(output_mutex_);
    output_pool_ = std::move(pool);
    output_buffers_ = std::move(buffers);
  }
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    output_width_ = width;
    output_height_ = height;
    output_ready_ = true;
    output_error_.clear();
  }
  return true;
}

void EisStage::drop_output_resources()
{
  std::lock_guard<std::mutex> lock(output_mutex_);
  output_pool_.reset();
  output_buffers_ = Buffers{};
}

bool EisStage::configure(std::string & error)
{
  error.clear();
  const int64_t now_ns = now_fn_();
  EisCalibrationLoad load = load_eis_calibration_file(config_.calibration_file);
  std::string classify_error;
  const EisBypassReason reason = classify_calibration(load, classify_error);
  const bool ready = reason == EisBypassReason::kNone;
  if (ready) {
    std::string resource_error;
    if (!setup_output_resources(load.calibration, resource_error)) {
      error = resource_error;
    }
    EisStabilizerConfig stabilizer_config;
    stabilizer_config.stabilization_tau_s = config_.stabilization_tau_s;
    stabilizer_config.warp_rows = config_.warp_rows;
    stabilizer_config.max_sample_gap_ns = config_.imu_max_sample_gap_ns;
    stabilizer_config.lookahead_frames = config_.lookahead_frames;
    stabilizer_ = std::make_unique<EisStabilizer>(stabilizer_config, load.calibration);
  } else {
    stabilizer_.reset();
    drop_output_resources();
  }
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    calibration_load_ = load;
    calibration_ready_ = ready;
    calibration_reason_ = reason;
    if (!ready) {
      output_ready_ = false;
      output_error_ = classify_error;
    }
    last_calibration_reload_ns_ = now_ns;
    EisControllerConfig controller_config;
    controller_config.requested = config_.enabled;
    controller_config.calibration_ready = ready;
    controller_config.calibration_reason = reason;
    controller_config.gpu_available = gpu_available_;
    controller_config.gpu_reason = gpu_reason_;
    controller_config.output_available = ready && output_ready_;
    controller_config.min_imu_rate_hz = config_.min_imu_rate_hz;
    controller_config.imu_timeout_ns = config_.imu_timeout_ns;
    controller_config.recovery_stable_ns = config_.recovery_stable_ns;
    controller_.configure(controller_config, now_ns);
  }
  return true;
}

bool EisStage::start(std::string & error)
{
  error.clear();
  if (running_.load()) {
    return true;
  }
  running_.store(true);
  if (config_.enabled && imu_reader_) {
    imu_reader_->start();
  }
  worker_thread_ = std::thread([this]() {loop();});
  return true;
}

void EisStage::stop()
{
  if (!running_.exchange(false)) {
    return;
  }
  if (worker_thread_.joinable()) {
    worker_thread_.join();
  }
  if (imu_reader_) {
    imu_reader_->stop();
  }
  FrameLease dropped;
  {
    std::lock_guard<std::mutex> lock(pending_mutex_);
    dropped = pending_;
    pending_ = FrameLease();
  }
}

void EisStage::loop()
{
  while (running_.load()) {
    const int64_t now_ns = now_fn_();
    if (!process_pending(now_ns)) {
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
  }
  if (backend_) {
    backend_->shutdown();
  }
}

void EisStage::offer(const FrameLease & lease, int64_t now_ns)
{
  (void)now_ns;
  if (!lease.valid()) {
    return;
  }
  bool replaced = false;
  FrameLease previous;
  {
    std::lock_guard<std::mutex> lock(pending_mutex_);
    replaced = pending_.valid();
    previous = pending_;
    pending_ = lease;
  }
  {
    std::lock_guard<std::mutex> lock(stats_mutex_);
    stats_.frames_offered++;
    if (replaced) {
      stats_.dropped_backpressure++;
    }
  }
}

void EisStage::add_consumer(const FrameConsumer & consumer)
{
  if (!consumer) {
    return;
  }
  std::lock_guard<std::mutex> lock(consumers_mutex_);
  consumers_.push_back(consumer);
}

void EisStage::dispatch(const FrameLease & lease, int64_t now_ns)
{
  if (!lease.valid()) {
    return;
  }
  std::vector<FrameConsumer> consumers;
  {
    std::lock_guard<std::mutex> lock(consumers_mutex_);
    consumers = consumers_;
  }
  for (const auto & consumer : consumers) {
    FrameLease hold = lease.retain("eis_consumer", now_ns);
    if (!hold.valid()) {
      continue;
    }
    consumer(hold, now_ns);
  }
}

void EisStage::record_bypass(const std::string & reason, const FrameMeta & meta)
{
  std::lock_guard<std::mutex> lock(stats_mutex_);
  stats_.frames_processed++;
  stats_.frames_bypass++;
  last_meta_ = meta;
  last_frame_stabilized_ = false;
  last_frame_reason_ = reason;
}

void EisStage::record_active(const FrameMeta & meta, int64_t warp_ns)
{
  std::lock_guard<std::mutex> lock(stats_mutex_);
  stats_.frames_processed++;
  stats_.frames_active++;
  stats_.warp_ns_last = warp_ns;
  stats_.warp_ns_max = std::max(stats_.warp_ns_max, warp_ns);
  if (warp_ns > config_.warp_budget_ns) {
    stats_.over_budget_frames++;
  }
  recent_warp_ns_.push_back(warp_ns);
  while (recent_warp_ns_.size() > 120) {
    recent_warp_ns_.pop_front();
  }
  last_meta_ = meta;
  last_frame_stabilized_ = true;
  last_frame_reason_.clear();
}

void EisStage::reload_calibration_if_due(int64_t now_ns)
{
  if (config_.calibration_reload_ns <= 0 || config_.calibration_file.empty()) {
    return;
  }
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (last_calibration_reload_ns_ > 0 &&
      now_ns - last_calibration_reload_ns_ < config_.calibration_reload_ns)
    {
      return;
    }
    last_calibration_reload_ns_ = now_ns;
  }
  {
    std::lock_guard<std::mutex> lock(stats_mutex_);
    stats_.calibration_reloads++;
  }
  EisCalibrationLoad load = load_eis_calibration_file(config_.calibration_file);
  std::string classify_error;
  const EisBypassReason reason = classify_calibration(load, classify_error);
  const bool ready = reason == EisBypassReason::kNone;
  std::string previous_version;
  bool previous_ready = false;
  uint32_t previous_width = 0;
  uint32_t previous_height = 0;
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    previous_ready = calibration_ready_;
    if (calibration_ready_) {
      previous_version = calibration_load_.calibration.version;
    }
    previous_width = output_width_;
    previous_height = output_height_;
  }
  bool rebuilt = false;
  if (ready) {
    const bool version_changed = previous_version != load.calibration.version;
    const bool geometry_changed =
      previous_width != load.calibration.stabilized_width ||
      previous_height != load.calibration.stabilized_height;
    if (!stabilizer_ || !previous_ready || version_changed || geometry_changed) {
      std::string resource_error;
      if (!setup_output_resources(load.calibration, resource_error)) {
        classify_error = resource_error;
      }
      EisStabilizerConfig stabilizer_config;
      stabilizer_config.stabilization_tau_s = config_.stabilization_tau_s;
      stabilizer_config.warp_rows = config_.warp_rows;
      stabilizer_config.max_sample_gap_ns = config_.imu_max_sample_gap_ns;
      stabilizer_config.lookahead_frames = config_.lookahead_frames;
      stabilizer_ = std::make_unique<EisStabilizer>(
        stabilizer_config, load.calibration);
      rebuilt = true;
    }
  } else if (stabilizer_ || previous_ready) {
    stabilizer_.reset();
    rebuilt = true;
  }
  if (!rebuilt) {
    return;
  }
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    calibration_load_ = load;
    calibration_ready_ = ready;
    calibration_reason_ = reason;
    if (!ready) {
      output_ready_ = false;
      output_error_ = classify_error;
    } else if (output_ready_) {
      output_error_.clear();
    }
    controller_.set_calibration(ready, reason, now_ns);
    controller_.set_output_available(ready && output_ready_);
  }
}

void EisStage::retry_gpu_if_due(int64_t now_ns)
{
  if (!config_.enabled) {
    return;
  }
  if (manual_hold_.load()) {
    return;
  }
  if (!config_.gpu_enabled || !backend_) {
    std::lock_guard<std::mutex> lock(state_mutex_);
    gpu_available_ = false;
    gpu_reason_ = EisBypassReason::kGpuUnavailable;
    controller_.set_gpu(false, gpu_reason_, now_ns);
    return;
  }
  bool calibration_ready = false;
  bool gpu_available = false;
  int64_t last_attempt = 0;
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    calibration_ready = calibration_ready_;
    gpu_available = gpu_available_;
    last_attempt = last_gpu_attempt_ns_;
  }
  if (gpu_available || !calibration_ready) {
    return;
  }
  if (last_attempt > 0 && now_ns - last_attempt < config_.gpu_retry_ns) {
    return;
  }
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    last_gpu_attempt_ns_ = now_ns;
  }
  {
    std::lock_guard<std::mutex> lock(stats_mutex_);
    stats_.gpu_init_attempts++;
  }
  std::string init_error;
  const bool ok = backend_->init(init_error);
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    gpu_available_ = ok;
    if (ok) {
      gpu_error_.clear();
      gpu_reason_ = EisBypassReason::kNone;
    } else {
      gpu_error_ = init_error.empty() ? "GPU init failed" : init_error;
      gpu_reason_ = EisBypassReason::kGpuInitFailed;
    }
    controller_.set_gpu(ok, gpu_reason_, now_ns);
  }
  if (!ok) {
    std::lock_guard<std::mutex> lock(stats_mutex_);
    stats_.gpu_init_failures++;
  }
}

EisDecision EisStage::tick(int64_t now_ns)
{
  if (now_ns <= 0) {
    now_ns = now_fn_();
  }
  reload_calibration_if_due(now_ns);
  if (manual_retry_requested_.exchange(false)) {
    manual_hold_.store(false);
    std::lock_guard<std::mutex> lock(state_mutex_);
    last_gpu_attempt_ns_ = 0;
    if (gpu_available_) {
      controller_.set_gpu(true, EisBypassReason::kNone, now_ns);
    }
  }
  if (auto_requested_.exchange(false)) {
    manual_hold_.store(false);
  }
  retry_gpu_if_due(now_ns);
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (manual_hold_.load()) {
      controller_.set_gpu(false, EisBypassReason::kManualHold, now_ns);
    } else if (controller_.status().gpu_reason == EisBypassReason::kManualHold) {
      controller_.set_gpu(
        gpu_available_, gpu_available_ ? EisBypassReason::kNone : gpu_reason_,
        now_ns);
    }
  }
  {
    std::lock_guard<std::mutex> lock(output_mutex_);
    if (output_pool_) {
      output_pool_->poll_watchdog(now_ns);
    }
  }
  const ImuHealth imu = imu_reader_ ? imu_reader_->health(now_ns) : ImuHealth{};
  EisDecision decision;
  uint64_t transitions_to_active = 0;
  uint64_t transitions_to_bypass = 0;
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    decision = controller_.evaluate(imu, now_ns);
    const EisControllerStatus status = controller_.status();
    transitions_to_active = status.transitions_to_active;
    transitions_to_bypass = status.transitions_to_bypass;
  }
  {
    std::lock_guard<std::mutex> lock(stats_mutex_);
    stats_.transitions_to_active = transitions_to_active;
    stats_.transitions_to_bypass = transitions_to_bypass;
  }
  return decision;
}

bool EisStage::poll_imu_once(int64_t now_ns)
{
  return imu_reader_ ? imu_reader_->poll_once(now_ns) : false;
}

bool EisStage::apply_manual_action(
  const std::string & action, std::string & error)
{
  error.clear();
  if (action != "hold" && action != "retry" && action != "auto") {
    error = "unknown action " + action;
    return false;
  }
  if (action == "auto") {
    auto_requested_.store(true);
    manual_retry_requested_.store(false);
    return true;
  }
  bool requested = false;
  bool active = false;
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    const EisControllerStatus controller_status = controller_.status();
    requested = controller_status.requested;
    active = controller_status.active;
  }
  if (!requested || (active && !manual_hold_.load())) {
    error = "eis is not degraded";
    return false;
  }
  if (action == "hold") {
    manual_hold_.store(true);
    manual_retry_requested_.store(false);
    return true;
  }
  manual_hold_.store(false);
  manual_retry_requested_.store(true);
  return true;
}

bool EisStage::process_pending(int64_t now_ns)
{
  FrameLease raw;
  {
    std::lock_guard<std::mutex> lock(pending_mutex_);
    raw = pending_;
    pending_ = FrameLease();
  }
  if (!raw.valid()) {
    tick(now_ns);
    return false;
  }
  return process_once(raw, now_ns);
}

bool EisStage::process_once(const FrameLease & raw_lease, int64_t now_ns)
{
  if (!raw_lease.valid()) {
    return false;
  }
  if (now_ns <= 0) {
    now_ns = now_fn_();
  }
  EisDecision decision = tick(now_ns);

  EisCalibration calibration;
  bool calibration_ready = false;
  bool output_ready = false;
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    calibration_ready = calibration_ready_;
    output_ready = output_ready_;
    calibration = calibration_load_.calibration;
    if (decision.active && calibration_ready && output_ready) {
      const std::string & frame_version = raw_lease.meta().calibration_version;
      if ((!frame_version.empty() && frame_version != calibration.version) ||
        raw_lease.meta().width != calibration.source_width ||
        raw_lease.meta().height != calibration.source_height)
      {
        decision.active = false;
        decision.reason = EisBypassReason::kCalibrationMismatch;
      }
    }
  }

  if (!decision.active) {
    if (stabilizer_) {
      stabilizer_->reset();
    }
    std::string reason = reason_text(decision.reason);
    if (decision.reason == EisBypassReason::kCalibrationMismatch &&
      (raw_lease.meta().width != calibration.source_width ||
      raw_lease.meta().height != calibration.source_height))
    {
      reason = "calibration_source_mismatch";
    }
    dispatch(raw_lease, now_ns);
    record_bypass(reason, raw_lease.meta());
    return true;
  }

  if (!stabilizer_ || !output_pool_) {
    dispatch(raw_lease, now_ns);
    record_bypass("output_pool_unavailable", raw_lease.meta());
    return true;
  }

  const std::vector<ImuSample> samples = imu_reader_->snapshot();
  EisWarpPlan plan;
  std::string plan_error;
  if (!stabilizer_->plan_frame(
      samples, raw_lease.meta().capture_ts_mono_ns, plan, plan_error))
  {
    {
      std::lock_guard<std::mutex> lock(stats_mutex_);
      stats_.plan_failures++;
    }
    stabilizer_->reset();
    dispatch(raw_lease, now_ns);
    record_bypass(
      plan_error.empty() ? "warp_plan_failed" : plan_error, raw_lease.meta());
    return true;
  }

  FrameMeta output_meta = raw_lease.meta();
  output_meta.width = plan.output_width;
  output_meta.height = plan.output_height;
  output_meta.stride = plan.output_stride;
  output_meta.aligned_height = plan.output_aligned_height;
  output_meta.uv_offset = plan.output_uv_offset;
  output_meta.buffer_bytes = static_cast<size_t>(plan.output_uv_offset) * 3 / 2;
  output_meta.crop = CropRect{0, 0, plan.output_width, plan.output_height};
  output_meta.eis.valid = true;
  mat3_to_floats(plan.matrix, output_meta.eis.matrix);
  mat3_to_floats(plan.k_stab, output_meta.eis.k_stab);
  mat3_to_floats(plan.virtual_rotation, output_meta.eis.virtual_rotation);
  output_meta.eis.source_crop = plan.source_crop;
  output_meta.eis.lookahead_frames = plan.lookahead_frames;
  output_meta.eis.warp_rows = plan.rows;
  output_meta.eis.calibration_version = calibration.version;
  output_meta.eis.imu_time_offset_sec = calibration.time_offset_sec;
  output_meta.eis.imu_rate_hz = 0.0;
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    const EisControllerStatus controller_status = controller_.status();
    output_meta.eis.imu_rate_hz = controller_status.last_imu.rate_hz;
    source_crop_ = plan.source_crop;
  }
  output_meta.eis.imu_sample_ts_mono_ns = plan.imu_sample_ts_mono_ns;
  output_meta.eis_done_ts_mono_ns = now_ns;
  output_meta.calibration_version = calibration.version;
  if (!frame_meta_consistent(output_meta)) {
    dispatch(raw_lease, now_ns);
    record_bypass("metadata_invalid", raw_lease.meta());
    return true;
  }

  FrameLease output_lease;
  {
    std::lock_guard<std::mutex> lock(output_mutex_);
    if (output_pool_) {
      output_lease = output_pool_->acquire(
        output_meta, "eis", now_ns, FramePriority::kHigh);
    }
  }
  if (!output_lease.valid()) {
    {
      std::lock_guard<std::mutex> lock(stats_mutex_);
      stats_.dropped_output_pool++;
    }
    dispatch(raw_lease, now_ns);
    record_bypass("output_pool_exhausted", raw_lease.meta());
    return true;
  }

  EisWarpParams params;
  params.intrinsics = plan.intrinsics;
  params.source_width = raw_lease.meta().width;
  params.source_height = raw_lease.meta().height;
  params.source_stride = raw_lease.meta().stride;
  params.source_uv_offset = static_cast<uint32_t>(raw_lease.meta().uv_offset);
  params.output_width = plan.output_width;
  params.output_height = plan.output_height;
  params.output_stride = plan.output_stride;
  params.output_aligned_height = plan.output_aligned_height;
  params.output_uv_offset = plan.output_uv_offset;
  params.rows = plan.rows;
  for (uint32_t row = 0; row < plan.rows && row < kMaxEisWarpRows; ++row) {
    params.row_matrices[row] = plan.row_matrices[row];
  }
  EisWarpRequest request{raw_lease, output_lease, params};
  std::string warp_error;
  const int64_t warp_start_ns = now_fn_();
  const bool warped = backend_ && backend_->warp(request, warp_error);
  const int64_t warp_end_ns = now_fn_();
  const int64_t warp_ns = std::max<int64_t>(0, warp_end_ns - warp_start_ns);
  if (!warped) {
    {
      std::lock_guard<std::mutex> lock(stats_mutex_);
      stats_.warp_failures++;
    }
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      gpu_available_ = false;
      gpu_reason_ = EisBypassReason::kGpuWarpFailed;
      gpu_error_ = warp_error.empty() ? "GPU warp failed" : warp_error;
      last_gpu_attempt_ns_ = now_ns;
      controller_.set_gpu(false, gpu_reason_, now_ns);
    }
    if (backend_) {
      backend_->shutdown();
    }
    if (stabilizer_) {
      stabilizer_->reset();
    }
    output_lease = FrameLease();
    dispatch(raw_lease, now_ns);
    record_bypass("gpu_warp_failed", raw_lease.meta());
    return true;
  }

  dispatch(output_lease, now_ns);
  record_active(output_meta, warp_ns);
  return true;
}

EisStageStats EisStage::stats() const
{
  EisStageStats result;
  std::vector<int64_t> recent;
  {
    std::lock_guard<std::mutex> lock(stats_mutex_);
    result = stats_;
    recent.assign(recent_warp_ns_.begin(), recent_warp_ns_.end());
    result.warp_ms_p50 = percentile(recent, 0.5);
    result.warp_ms_p95 = percentile(recent, 0.95);
  }
  return result;
}

EisStageStatus EisStage::status(int64_t now_ns) const
{
  if (now_ns <= 0) {
    now_ns = now_fn_();
  }
  EisStageStatus status;
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    status.controller = controller_.status();
    status.calibration_loaded = calibration_load_.file_loaded;
    status.calibration_complete = calibration_load_.complete;
    status.calibration_version = calibration_load_.version;
    status.calibration_missing_fields = calibration_load_.missing_fields;
    status.calibration_error = calibration_load_.error;
    status.gpu_enabled = config_.gpu_enabled;
    status.gpu_available = gpu_available_;
    status.gpu_error = gpu_error_;
    status.gpu_backend = gpu_backend_name_;
    status.lookahead_frames = config_.lookahead_frames;
    status.output_width = output_width_;
    status.output_height = output_height_;
    status.source_crop = source_crop_;
    status.output_ready = output_ready_;
    status.output_error = output_error_;
    status.manual_hold = manual_hold_.load();
  }
  {
    std::lock_guard<std::mutex> lock(stats_mutex_);
    status.last_meta = last_meta_;
    status.last_frame_stabilized = last_frame_stabilized_;
    status.last_frame_reason = last_frame_reason_;
  }
  status.imu = imu_reader_ ? imu_reader_->health(now_ns) : ImuHealth{};
  return status;
}

FramePoolStats EisStage::output_pool_stats() const
{
  std::lock_guard<std::mutex> lock(output_mutex_);
  if (!output_pool_) {
    return FramePoolStats{};
  }
  return output_pool_->stats();
}
}  // namespace robot_webrtc::av
