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
#include "robot_webrtc/av/encode/encode_stage.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <utility>

#if defined(__linux__)
#include <sched.h>
#endif

namespace robot_webrtc::av
{
namespace
{
constexpr int64_t kDrainOnStopNs = 100'000'000LL;
constexpr int64_t kGeometryDrainTimeoutNs = 50'000'000LL;

std::vector<VideoEncoderConfig> default_software_profiles()
{
  VideoEncoderConfig primary;
  primary.width = 768;
  primary.height = 432;
  primary.fps = 15;
  primary.bitrate_bps = 2'000'000;
  primary.gop_frames = 15;
  VideoEncoderConfig reduced;
  reduced.width = 640;
  reduced.height = 360;
  reduced.fps = 20;
  reduced.bitrate_bps = 1'500'000;
  reduced.gop_frames = 20;
  return {primary, reduced};
}

#if defined(__linux__)
void pin_current_thread_to_a55()
{
  cpu_set_t allowed;
  CPU_ZERO(&allowed);
  if (sched_getaffinity(0, sizeof(allowed), &allowed) != 0) {
    return;
  }
  cpu_set_t target;
  CPU_ZERO(&target);
  for (int cpu = 0; cpu < 4; ++cpu) {
    if (CPU_ISSET(cpu, &allowed)) {
      CPU_SET(cpu, &target);
    }
  }
  if (CPU_COUNT(&target) > 0) {
    sched_setaffinity(0, sizeof(target), &target);
  }
}
#endif
}  // namespace

EncodeStage::EncodeStage(
  EncodeStageConfig config, std::unique_ptr<VideoEncoder> encoder,
  common::NowFn now_fn, std::unique_ptr<VideoScaler> scaler)
: config_(std::move(config)),
  encoder_(std::move(encoder)),
  scaler_(std::move(scaler)),
  now_fn_(std::move(now_fn)),
  latency_stats_(512)
{
  if (!now_fn_) {
    now_fn_ = common::monotonic_now_ns;
  }
  config_.max_pending_frames = std::clamp<size_t>(config_.max_pending_frames, 1, 16);
  config_.max_queue_bytes = std::max<size_t>(config_.max_queue_bytes, 1);
  config_.primary_failure_threshold = std::max(1, config_.primary_failure_threshold);
  config_.primary_encode_timeout_ns = std::max<int64_t>(
    100'000'000LL, config_.primary_encode_timeout_ns);
  software_profiles_ = config_.software_profiles.empty() ?
    default_software_profiles() : config_.software_profiles;
  active_config_ = config_.encoder;
  probe_backoff_ns_ = config_.recovery.probe_interval_ns;
}

EncodeStage::EncodeStage(
  EncodeStageConfig config,
  std::function<std::unique_ptr<VideoEncoder>(std::string &)> primary_factory,
  std::function<std::unique_ptr<VideoEncoder>(std::string &)> fallback_factory,
  common::NowFn now_fn, std::unique_ptr<VideoScaler> scaler)
: EncodeStage(
    std::move(config), std::unique_ptr<VideoEncoder>(), std::move(now_fn),
    std::move(scaler))
{
  config_.primary_encoder_factory = std::move(primary_factory);
  config_.fallback_encoder_factory = std::move(fallback_factory);
  encoder_from_factory_ = true;
}

EncodeStage::~EncodeStage()
{
  stop();
}

bool EncodeStage::start(std::string & error)
{
  error.clear();
  if (running_.load()) {
    return true;
  }
  if (started_) {
    error = "encode stage already stopped";
    return false;
  }
  if (!config_.enabled) {
    started_ = true;
    return true;
  }
  if (!initEncoders(error)) {
    {
      std::lock_guard<std::mutex> lock(error_mutex_);
      last_error_ = error;
    }
    return false;
  }
  started_ = true;
  running_.store(true);
  worker_thread_ = std::thread([this]() {loop();});
  return true;
}

bool EncodeStage::initEncoders(std::string & error)
{
  std::string primary_error;
  if (!encoder_ && config_.primary_encoder_factory) {
    std::string factory_error;
    encoder_ = config_.primary_encoder_factory(factory_error);
    if (!encoder_) {
      primary_error = factory_error.empty() ?
        "video encoder unavailable" : factory_error;
    }
  } else if (!encoder_) {
    primary_error = "video encoder unavailable";
  }
  if (encoder_) {
    std::string open_error;
    if (encoder_->open(config_.encoder, open_error)) {
      std::lock_guard<std::mutex> lock(stats_mutex_);
      active_config_ = config_.encoder;
      return true;
    }
    primary_error = open_error.empty() ?
      "video encoder open failed" : open_error;
    encoder_->close();
    encoder_.reset();
  }
  if (config_.fallback_enabled && config_.fallback_encoder_factory) {
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      fallback_active_ = true;
      primary_error_ = primary_error;
      software_profile_index_ = 0;
      primary_failure_streak_ = 0;
      probe_healthy_count_ = 0;
      last_probe_healthy_ns_ = 0;
      probe_backoff_ns_ = config_.recovery.probe_interval_ns;
      next_probe_ns_ = now_fn_() + probe_backoff_ns_;
      probe_waiting_ = false;
    }
    std::string fallback_error;
    if (openFallbackEncoder(fallback_error)) {
      {
        std::lock_guard<std::mutex> lock(state_mutex_);
        fallback_switches_++;
      }
      {
        std::lock_guard<std::mutex> lock(error_mutex_);
        last_error_ = primary_error;
      }
      requestKeyframe();
      return true;
    }
    error = primary_error.empty() ? fallback_error :
      primary_error + "; software fallback: " + fallback_error;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      primary_error_ = error;
    }
    return false;
  }
  error = primary_error.empty() ? "video encoder unavailable" : primary_error;
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    primary_error_ = error;
  }
  return false;
}

bool EncodeStage::openFallbackEncoder(std::string & error)
{
  error.clear();
  if (!config_.fallback_encoder_factory) {
    error = "software encoder unavailable";
    return false;
  }
  int start_index = 0;
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    start_index = software_profiles_.empty() ? 0 : std::clamp(
      software_profile_index_, 0,
      static_cast<int>(software_profiles_.size()) - 1);
  }
  std::string last_error;
  for (size_t i = static_cast<size_t>(start_index);
    i < software_profiles_.size(); ++i)
  {
    const VideoEncoderConfig & profile = software_profiles_[i];
    std::string factory_error;
    std::unique_ptr<VideoEncoder> candidate =
      config_.fallback_encoder_factory(factory_error);
    if (!candidate) {
      error = factory_error.empty() ?
        "software encoder unavailable" : factory_error;
      return false;
    }
    std::string open_error;
    if (!candidate->open(profile, open_error)) {
      last_error = open_error.empty() ?
        "software encoder open failed" : open_error;
      candidate->close();
      continue;
    }
    encoder_ = std::move(candidate);
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      software_profile_index_ = static_cast<int>(i);
    }
    {
      std::lock_guard<std::mutex> lock(stats_mutex_);
      active_config_ = profile;
    }
    return true;
  }
  error = last_error.empty() ? "software encoder unavailable" : last_error;
  return false;
}

void EncodeStage::closeProbeCandidate()
{
  if (probe_candidate_.encoder) {
    probe_candidate_.encoder->close();
    probe_candidate_.encoder.reset();
  }
  probe_candidate_.submit_ns = 0;
}

void EncodeStage::switchToFallback(const std::string & error)
{
  if (encoder_) {
    encoder_->close();
    encoder_.reset();
  }
  closeProbeCandidate();
  pending_submits_.clear();
  pending_submit_depth_.store(0);
  has_submitted_geometry_ = false;
  submitted_width_ = 0;
  submitted_height_ = 0;
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    fallback_active_ = true;
    primary_error_ = error;
    software_profile_index_ = 0;
    primary_failure_streak_ = 0;
    probe_healthy_count_ = 0;
    last_probe_healthy_ns_ = 0;
    probe_backoff_ns_ = config_.recovery.probe_interval_ns;
    next_probe_ns_ = now_fn_() + probe_backoff_ns_;
    manual_retry_active_ = false;
    probe_waiting_ = false;
  }
  {
    std::lock_guard<std::mutex> lock(error_mutex_);
    last_error_ = error;
  }
  std::string fallback_error;
  if (openFallbackEncoder(fallback_error)) {
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      fallback_switches_++;
    }
    software_window_start_ns_ = 0;
    software_window_latency_ms_.clear();
    keyframe_request_pending_.store(true);
  } else {
    {
      std::lock_guard<std::mutex> lock(error_mutex_);
      last_error_ = error + "; software fallback failed: " + fallback_error;
    }
  }
}

void EncodeStage::pollProbeCandidate(int64_t now_ns)
{
  if (!probe_candidate_.encoder) {
    return;
  }
  VideoAccessUnit unit;
  if (probe_candidate_.encoder->pollAccessUnit(unit)) {
    recordProbeSuccess(now_ns);
    if (probe_candidate_.encoder) {
      closeProbeCandidate();
    }
    return;
  }
  if (probe_candidate_.submit_ns > 0 &&
    now_ns - probe_candidate_.submit_ns >= config_.primary_encode_timeout_ns)
  {
    closeProbeCandidate();
    recordProbeFailure(now_ns, "primary encode probe timeout");
  }
}

void EncodeStage::recordProbeSuccess(int64_t now_ns)
{
  bool threshold_reached = false;
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (manual_hold_ && !manual_retry_active_) {
      return;
    }
    probe_healthy_count_++;
    primary_probe_successes_++;
    last_probe_healthy_ns_ = now_ns;
    if (probe_healthy_count_ >= config_.recovery.healthy_windows) {
      threshold_reached = true;
    } else {
      next_probe_ns_ = now_ns + std::max<int64_t>(
        1, config_.recovery.healthy_window_spacing_ns);
      probe_waiting_ = false;
    }
  }
  if (!threshold_reached) {
    return;
  }
  std::string commit_error;
  if (commitPrimary(commit_error)) {
    return;
  }
  closeProbeCandidate();
  recordProbeFailure(now_ns, commit_error);
}

void EncodeStage::recordProbeFailure(int64_t now_ns, const std::string & error)
{
  closeProbeCandidate();
  int64_t next_backoff = config_.recovery.probe_interval_ns;
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    primary_probe_failures_++;
    primary_error_ = error.empty() ? "primary probe failed" : error;
    probe_healthy_count_ = 0;
    last_probe_healthy_ns_ = 0;
    manual_retry_active_ = false;
    const int64_t doubled = probe_backoff_ns_ >
      config_.recovery.probe_max_backoff_ns / 2 ?
      config_.recovery.probe_max_backoff_ns : probe_backoff_ns_ * 2;
    probe_backoff_ns_ = std::min(config_.recovery.probe_max_backoff_ns, doubled);
    next_backoff = probe_backoff_ns_;
    next_probe_ns_ = now_ns + next_backoff;
    probe_waiting_ = false;
  }
  {
    std::lock_guard<std::mutex> lock(error_mutex_);
    last_error_ = error.empty() ? "primary probe failed" : error;
  }
}

bool EncodeStage::commitPrimary(std::string & error)
{
  error.clear();
  if (!probe_candidate_.encoder) {
    error = "no primary probe candidate";
    return false;
  }
  // The probe candidate was opened with config_.encoder (plus the observed
  // geometry when the config leaves it at 0), so no reconfigure is needed.
  if (encoder_) {
    encoder_->close();
    encoder_.reset();
  }
  pending_submits_.clear();
  pending_submit_depth_.store(0);
  has_submitted_geometry_ = false;
  submitted_width_ = 0;
  submitted_height_ = 0;
  encoder_ = std::move(probe_candidate_.encoder);
  probe_candidate_.submit_ns = 0;
  {
    std::lock_guard<std::mutex> lock(stats_mutex_);
    active_config_ = config_.encoder;
  }
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    fallback_active_ = false;
    manual_hold_ = false;
    manual_retry_requested_ = false;
    manual_retry_active_ = false;
    auto_requested_ = false;
    probe_waiting_ = false;
    primary_error_.clear();
    probe_healthy_count_ = 0;
    last_probe_healthy_ns_ = 0;
    next_probe_ns_ = 0;
    probe_backoff_ns_ = config_.recovery.probe_interval_ns;
    primary_recoveries_++;
  }
  software_window_start_ns_ = 0;
  software_window_latency_ms_.clear();
  {
    std::lock_guard<std::mutex> lock(error_mutex_);
    last_error_.clear();
  }
  keyframe_request_pending_.store(true);
  return true;
}

void EncodeStage::applyControlFlags(int64_t now_ns)
{
  bool discard_candidate = false;
  bool force_failure = false;
  std::string force_failure_error;
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (force_primary_failure_requested_) {
      force_primary_failure_requested_ = false;
      force_failure = true;
      force_failure_error = force_primary_failure_error_.empty() ?
        "injected primary encoder failure" : force_primary_failure_error_;
    }
    if (auto_requested_) {
      auto_requested_ = false;
      manual_hold_ = false;
      manual_retry_requested_ = false;
      manual_retry_active_ = false;
      probe_healthy_count_ = 0;
      last_probe_healthy_ns_ = 0;
      probe_backoff_ns_ = config_.recovery.probe_interval_ns;
      if (fallback_active_) {
        next_probe_ns_ = now_ns + probe_backoff_ns_;
      }
      probe_waiting_ = false;
      discard_candidate = true;
    }
    if (manual_retry_requested_) {
      manual_retry_requested_ = false;
      probe_waiting_ = fallback_active_ && !probe_candidate_.encoder;
      discard_candidate = true;
    }
    if (fallback_active_ && !probe_candidate_.encoder && !probe_waiting_) {
      const bool can_probe = !manual_hold_ || manual_retry_active_;
      if (can_probe) {
        probe_waiting_ = now_ns >= next_probe_ns_;
      }
    }
  }
  if (discard_candidate) {
    closeProbeCandidate();
  }
  if (force_failure && !fallback_active_) {
    switchToFallback(force_failure_error);
  }
}

void EncodeStage::force_primary_failure(const std::string & error)
{
  std::lock_guard<std::mutex> lock(state_mutex_);
  force_primary_failure_requested_ = true;
  force_primary_failure_error_ = error;
  input_cv_.notify_one();
}

void EncodeStage::force_scaler_failure(const std::string & error)
{
  if (scaler_) {
    scaler_->force_fallback_for_test(error);
  }
}

void EncodeStage::maybeDegradeSoftwareProfile(int64_t now_ns)
{
  bool fallback = false;
  int profile_index = 0;
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    fallback = fallback_active_;
    profile_index = software_profile_index_;
  }
  if (!fallback || profile_index + 1 >=
    static_cast<int>(software_profiles_.size()))
  {
    return;
  }
  if (software_window_start_ns_ == 0) {
    software_window_start_ns_ = now_ns;
    return;
  }
  constexpr int64_t kWindowNs = 2'000'000'000LL;
  if (now_ns - software_window_start_ns_ < kWindowNs) {
    return;
  }
  std::vector<double> samples(
    software_window_latency_ms_.begin(), software_window_latency_ms_.end());
  software_window_latency_ms_.clear();
  software_window_start_ns_ = now_ns;
  if (samples.size() < 5) {
    return;
  }
  std::sort(samples.begin(), samples.end());
  const size_t index = std::min(
    samples.size() - 1,
    static_cast<size_t>(std::ceil(0.95 * static_cast<double>(samples.size()))) - 1);
  if (samples[index] <= config_.software_degrade_p95_ms) {
    return;
  }
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    software_profile_index_ = std::min(
      profile_index + 1, static_cast<int>(software_profiles_.size()) - 1);
  }
  if (encoder_) {
    encoder_->close();
    encoder_.reset();
  }
  pending_submits_.clear();
  pending_submit_depth_.store(0);
  has_submitted_geometry_ = false;
  submitted_width_ = 0;
  submitted_height_ = 0;
  std::string error;
  if (openFallbackEncoder(error)) {
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      fallback_switches_++;
    }
    keyframe_request_pending_.store(true);
  } else {
    {
      std::lock_guard<std::mutex> lock(error_mutex_);
      last_error_ = error;
    }
  }
}

bool EncodeStage::apply_manual_action(
  const std::string & action, const std::string & service, std::string & error)
{
  error.clear();
  if (service == "rga") {
    if (!scaler_) {
      error = "scaler unavailable";
      return false;
    }
    return scaler_->apply_manual_action(action, error);
  }
  if (service != "mpp") {
    error = "unknown service " + service;
    return false;
  }
  if (action != "hold" && action != "retry" && action != "auto") {
    error = "unknown action " + action;
    return false;
  }
  std::lock_guard<std::mutex> lock(state_mutex_);
  if (action == "hold") {
    if (!fallback_active_) {
      error = "mpp is not degraded";
      return false;
    }
    manual_hold_ = true;
    manual_retry_requested_ = false;
    manual_retry_active_ = false;
    probe_waiting_ = false;
    return true;
  }
  if (action == "retry") {
    if (!fallback_active_) {
      error = "mpp is not degraded";
      return false;
    }
    manual_hold_ = true;
    manual_retry_active_ = true;
    manual_retry_requested_ = true;
    probe_healthy_count_ = 0;
    last_probe_healthy_ns_ = 0;
    next_probe_ns_ = 0;
    probe_waiting_ = false;
    return true;
  }
  auto_requested_ = true;
  manual_hold_ = false;
  manual_retry_requested_ = false;
  return true;
}

void EncodeStage::stop()
{
  running_.store(false);
  input_cv_.notify_all();
  if (worker_thread_.joinable()) {
    worker_thread_.join();
  }
  closeProbeCandidate();
  if (encoder_) {
    encoder_->close();
  }
  pending_submits_.clear();
  pending_submit_depth_.store(0);
  std::deque<PendingFrame> leftover;
  {
    std::lock_guard<std::mutex> lock(input_mutex_);
    leftover.swap(pending_frames_);
  }
  if (!leftover.empty()) {
    std::lock_guard<std::mutex> lock(stats_mutex_);
    stats_.frames_dropped_on_stop += leftover.size();
  }
  leftover.clear();
}

void EncodeStage::offer(const FrameLease & lease, int64_t now_ns)
{
  if (!lease.valid() || !running_.load()) {
    return;
  }
  // Each consumer owns an independent hold; the capture pool requeues the
  // buffer only after this hold and every in-flight encoder reference are gone.
  FrameLease hold = lease.retain("encode", now_ns);
  if (!hold.valid()) {
    std::lock_guard<std::mutex> lock(stats_mutex_);
    stats_.frames_offered++;
    stats_.frames_dropped_input++;
    return;
  }

  PendingFrame dropped;
  bool replaced = false;
  {
    std::lock_guard<std::mutex> lock(input_mutex_);
    if (!running_.load()) {
      return;
    }
    while (pending_frames_.size() >= config_.max_pending_frames) {
      dropped = std::move(pending_frames_.front());
      pending_frames_.pop_front();
      replaced = true;
    }
    PendingFrame frame;
    frame.lease = std::move(hold);
    frame.offer_ts_mono_ns = now_ns;
    pending_frames_.push_back(std::move(frame));
    input_queue_max_depth_ = std::max<uint64_t>(
      input_queue_max_depth_, pending_frames_.size());
  }
  {
    std::lock_guard<std::mutex> lock(stats_mutex_);
    stats_.frames_offered++;
    if (replaced) {
      stats_.frames_dropped_input++;
      stats_.keyframe_requests++;
    }
  }
  if (replaced) {
    keyframe_request_pending_.store(true);
  }
  input_cv_.notify_one();
}

void EncodeStage::requestKeyframe()
{
  keyframe_request_pending_.store(true);
  {
    std::lock_guard<std::mutex> lock(stats_mutex_);
    stats_.keyframe_requests++;
  }
  input_cv_.notify_one();
}

void EncodeStage::requestReconfigure(const VideoEncoderConfig & config)
{
  {
    std::lock_guard<std::mutex> lock(reconfigure_mutex_);
    pending_config_ = config;
    reconfigure_pending_ = true;
  }
  input_cv_.notify_one();
}

EncodeOutput EncodeStage::addOutput(const std::string & name, size_t max_queue_bytes)
{
  const size_t budget = max_queue_bytes == 0 ? config_.max_queue_bytes : max_queue_bytes;
  auto queue = std::make_shared<EncodedFrameQueue>(budget);
  EncodeOutput output;
  output.name = name;
  output.queue = queue;
  {
    std::lock_guard<std::mutex> lock(outputs_mutex_);
    output.id = next_output_id_++;
    OutputEntry entry;
    entry.id = output.id;
    entry.name = name;
    entry.queue = std::move(queue);
    entry.waiting_for_keyframe = true;
    outputs_.push_back(std::move(entry));
  }
  // A new viewer starts with an IDR so its first access unit is decodable.
  requestKeyframe();
  return output;
}

void EncodeStage::removeOutput(uint64_t id)
{
  std::lock_guard<std::mutex> lock(outputs_mutex_);
  outputs_.erase(
    std::remove_if(
      outputs_.begin(), outputs_.end(),
      [id](const OutputEntry & entry) {return entry.id == id;}),
    outputs_.end());
}

void EncodeStage::loop()
{
#if defined(__linux__)
  cpu_set_t original_affinity;
  const bool have_original_affinity =
    sched_getaffinity(0, sizeof(original_affinity), &original_affinity) == 0;
  bool pinned_a55 = false;
#endif
  while (running_.load()) {
    bool software_active = false;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      software_active = fallback_active_;
    }
#if defined(__linux__)
    if (software_active && !pinned_a55) {
      pin_current_thread_to_a55();
      pinned_a55 = true;
    } else if (!software_active && pinned_a55 && have_original_affinity) {
      sched_setaffinity(0, sizeof(original_affinity), &original_affinity);
      pinned_a55 = false;
    }
#endif
    (void)software_active;
    const int64_t loop_now_ns = now_fn_();
    applyControlFlags(loop_now_ns);
    pollProbeCandidate(loop_now_ns);
    drainEncoder();
    bool primary_active = false;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      primary_active = !fallback_active_;
    }
    if (primary_active && encoder_ && !pending_submits_.empty() &&
      now_fn_() - pending_submits_.front().submit_ts_mono_ns >=
      config_.primary_encode_timeout_ns)
    {
      switchToFallback("primary encode timeout");
    }
    maybeDegradeSoftwareProfile(now_fn_());
    if (applyPendingReconfigure()) {
      continue;
    }
    if (!running_.load()) {
      break;
    }
    // Do not queue another frame while a reconfigure is waiting for the
    // in-flight frames to drain; submitFrame() will refuse a size change with
    // old frames in flight anyway.
    {
      std::lock_guard<std::mutex> lock(reconfigure_mutex_);
      if (reconfigure_pending_) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
        continue;
      }
    }

    PendingFrame frame;
    bool have_frame = false;
    {
      std::unique_lock<std::mutex> lock(input_mutex_);
      input_cv_.wait_for(
        lock, std::chrono::milliseconds(2),
        [this]() {
          if (!running_.load() || !pending_frames_.empty()) {
            return true;
          }
          std::lock_guard<std::mutex> reconfigure_lock(reconfigure_mutex_);
          return reconfigure_pending_;
        });
      if (!pending_frames_.empty()) {
        frame = std::move(pending_frames_.front());
        pending_frames_.pop_front();
        have_frame = true;
      }
    }
    if (!have_frame) {
      applyControlFlags(now_fn_());
      pollProbeCandidate(now_fn_());
      maybeDegradeSoftwareProfile(now_fn_());
      continue;
    }
    {
      std::lock_guard<std::mutex> reconfigure_lock(reconfigure_mutex_);
      if (reconfigure_pending_) {
        std::lock_guard<std::mutex> input_lock(input_mutex_);
        pending_frames_.push_front(std::move(frame));
        continue;
      }
    }

    uint32_t target_width = 0;
    uint32_t target_height = 0;
    target_geometry(frame.lease, target_width, target_height);
    if (!pending_submits_.empty() && has_submitted_geometry_ &&
      (target_width != submitted_width_ ||
      target_height != submitted_height_))
    {
      // Geometry changed while frames of the old size are in flight (for
      // example EIS bypass -> active).  Drain them before reconfiguring.
      const int64_t start_ns = now_fn_();
      while (!pending_submits_.empty() && running_.load()) {
        drainEncoder();
        if (pending_submits_.empty()) {
          break;
        }
        if (now_fn_() - start_ns >= kGeometryDrainTimeoutNs) {
          break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
      }
      if (!pending_submits_.empty()) {
        {
          std::lock_guard<std::mutex> lock(stats_mutex_);
          stats_.frames_dropped_input++;
          stats_.keyframe_requests++;
        }
        keyframe_request_pending_.store(true);
        continue;
      }
    }
    submitFrame(std::move(frame));
  }

  const int64_t drain_start_ns = now_fn_();
  while (!pending_submits_.empty() && now_fn_() - drain_start_ns < kDrainOnStopNs) {
    drainEncoder();
    if (pending_submits_.empty()) {
      break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  drainEncoder();
}

bool EncodeStage::applyPendingReconfigure()
{
  VideoEncoderConfig config;
  bool pending = false;
  {
    std::lock_guard<std::mutex> lock(reconfigure_mutex_);
    pending = reconfigure_pending_;
    config = pending_config_;
  }
  if (!pending) {
    return false;
  }
  if (!pending_submits_.empty()) {
    return false;
  }
  {
    std::lock_guard<std::mutex> lock(reconfigure_mutex_);
    reconfigure_pending_ = false;
  }
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (fallback_active_) {
      return true;
    }
  }
  if (!encoder_) {
    return true;
  }
  std::string error;
  if (!encoder_->reconfigure(config, error)) {
    std::lock_guard<std::mutex> lock(error_mutex_);
    last_error_ = error.empty() ? "video encoder reconfigure failed" : error;
    return true;
  }
  {
    std::lock_guard<std::mutex> lock(stats_mutex_);
    stats_.reconfigures++;
    active_config_ = config;
  }
  return true;
}

void EncodeStage::target_geometry(
  const FrameLease & lease, uint32_t & width, uint32_t & height) const
{
  width = lease.meta().width;
  height = lease.meta().height;
  VideoEncoderConfig config;
  {
    std::lock_guard<std::mutex> lock(stats_mutex_);
    config = active_config_;
  }
  if (config.width > 0 && config.height > 0) {
    width = static_cast<uint32_t>(config.width);
    height = static_cast<uint32_t>(config.height);
  }
}

void EncodeStage::submitFrame(PendingFrame frame)
{
  if (!encoder_) {
    std::lock_guard<std::mutex> lock(stats_mutex_);
    stats_.frames_dropped_input++;
    stats_.put_failures++;
    return;
  }
  if (keyframe_request_pending_.exchange(false)) {
    encoder_->requestKeyframe();
    std::lock_guard<std::mutex> lock(stats_mutex_);
    stats_.idr_requests_applied++;
  }
  FrameLease submit_lease = frame.lease;
  const FrameLease raw_lease = frame.lease;
  uint32_t target_width = 0;
  uint32_t target_height = 0;
  target_geometry(submit_lease, target_width, target_height);
  if (submit_lease.meta().width != target_width ||
    submit_lease.meta().height != target_height)
  {
    if (scaler_ == nullptr) {
      {
        std::lock_guard<std::mutex> lock(error_mutex_);
        last_error_ = "frame geometry does not match configured encoder size";
      }
      {
        std::lock_guard<std::mutex> lock(stats_mutex_);
        stats_.put_failures++;
        stats_.keyframe_requests++;
      }
      keyframe_request_pending_.store(true);
      return;
    }
    FrameLease scaled;
    std::string scale_error;
    if (!scaler_->scale(
        submit_lease, target_width, target_height, scaled, scale_error))
    {
      {
        std::lock_guard<std::mutex> lock(error_mutex_);
        last_error_ = scale_error.empty() ? "video scaler failed" : scale_error;
      }
      {
        std::lock_guard<std::mutex> lock(stats_mutex_);
        stats_.scale_failures++;
        stats_.keyframe_requests++;
      }
      keyframe_request_pending_.store(true);
      return;
    }
    submit_lease = std::move(scaled);
  }
  std::string error;
  const int64_t submit_now_ns = now_fn_();
  bool fallback = false;
  bool start_probe = false;
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    fallback = fallback_active_;
    if (fallback && !probe_waiting_ && !probe_candidate_.encoder) {
      const bool can_probe = !manual_hold_ || manual_retry_active_ ||
        manual_retry_requested_;
      if (can_probe && submit_now_ns >= next_probe_ns_) {
        probe_waiting_ = true;
      }
    }
    if (fallback && probe_waiting_ && !probe_candidate_.encoder &&
      config_.primary_encoder_factory)
    {
      probe_waiting_ = false;
      manual_retry_requested_ = false;
      start_probe = true;
    }
  }
  if (start_probe) {
    // Probe the primary encoder at its configured geometry with the unscaled
    // frame, never with the software fallback's scaled lease.
    VideoEncoderConfig probe_config = config_.encoder;
    if (probe_config.width <= 0 || probe_config.height <= 0) {
      probe_config.width = static_cast<int>(raw_lease.meta().width);
      probe_config.height = static_cast<int>(raw_lease.meta().height);
    }
    FrameLease probe_source = raw_lease;
    if (raw_lease.meta().width != static_cast<uint32_t>(probe_config.width) ||
      raw_lease.meta().height != static_cast<uint32_t>(probe_config.height))
    {
      if (submit_lease.meta().width ==
        static_cast<uint32_t>(probe_config.width) &&
        submit_lease.meta().height ==
        static_cast<uint32_t>(probe_config.height))
      {
        probe_source = submit_lease;
      } else if (scaler_ != nullptr) {
        FrameLease rescaled;
        std::string scale_error;
        if (scaler_->scale(
            raw_lease, static_cast<uint32_t>(probe_config.width),
            static_cast<uint32_t>(probe_config.height), rescaled, scale_error))
        {
          probe_source = std::move(rescaled);
        }
      }
    }
    std::string factory_error;
    std::unique_ptr<VideoEncoder> candidate =
      config_.primary_encoder_factory(factory_error);
    if (!candidate) {
      recordProbeFailure(
        submit_now_ns,
        factory_error.empty() ? "primary encoder unavailable" : factory_error);
    } else {
      std::string open_error;
      if (!candidate->open(probe_config, open_error)) {
        candidate->close();
        recordProbeFailure(
          submit_now_ns,
          open_error.empty() ? "primary probe open failed" : open_error);
      } else {
        FrameLease probe_lease = probe_source.retain("encode_probe", submit_now_ns);
        std::string put_error;
        if (!probe_lease.valid() || !candidate->putFrame(probe_lease, put_error)) {
          candidate->close();
          recordProbeFailure(
            submit_now_ns,
            put_error.empty() ? "primary probe putFrame failed" : put_error);
        } else {
          probe_candidate_.encoder = std::move(candidate);
          probe_candidate_.submit_ns = submit_now_ns;
          probe_candidate_.config = probe_config;
        }
      }
    }
  }
  if (!encoder_->putFrame(submit_lease, error)) {
    const std::string message = error.empty() ?
      "video encoder putFrame failed" : error;
    {
      std::lock_guard<std::mutex> lock(error_mutex_);
      last_error_ = message;
    }
    {
      std::lock_guard<std::mutex> lock(stats_mutex_);
      stats_.put_failures++;
      stats_.keyframe_requests++;
    }
    if (!fallback) {
      int streak = 0;
      {
        std::lock_guard<std::mutex> lock(state_mutex_);
        streak = ++primary_failure_streak_;
      }
      if (streak >= config_.primary_failure_threshold) {
        switchToFallback(message);
      }
    }
    keyframe_request_pending_.store(true);
    return;
  }
  if (!fallback) {
    std::lock_guard<std::mutex> lock(state_mutex_);
    primary_failure_streak_ = 0;
  }
  {
    std::lock_guard<std::mutex> lock(stats_mutex_);
    stats_.frames_submitted++;
  }
  PendingSubmit pending;
  pending.frame_id = submit_lease.meta().frame_id;
  pending.offer_ts_mono_ns = frame.offer_ts_mono_ns;
  pending.submit_ts_mono_ns = submit_now_ns;
  pending.meta = submit_lease.meta();
  pending.meta.encode_submit_ts_mono_ns = submit_now_ns;
  pending_submits_.push_back(std::move(pending));
  pending_submit_depth_.store(pending_submits_.size());
  submitted_width_ = target_width;
  submitted_height_ = target_height;
  has_submitted_geometry_ = true;
}

void EncodeStage::drainEncoder()
{
  if (!encoder_) {
    return;
  }
  VideoAccessUnit unit;
  while (encoder_->pollAccessUnit(unit)) {
    const int64_t done_ns = now_fn_();
    int64_t submit_ns = done_ns;
    int64_t offer_ns = done_ns;
    if (!pending_submits_.empty()) {
      PendingSubmit submit = pending_submits_.front();
      pending_submits_.pop_front();
      pending_submit_depth_.store(pending_submits_.size());
      offer_ns = submit.offer_ts_mono_ns;
      submit_ns = submit.submit_ts_mono_ns != 0 ?
        submit.submit_ts_mono_ns : submit.offer_ts_mono_ns;
      if (unit.frame_id == 0) {
        unit.frame_id = submit.frame_id;
      }
      unit.meta = std::move(submit.meta);
      unit.meta.encode_done_ts_mono_ns = done_ns;
      if (unit.meta.frame_id != 0) {
        // The sidecar is authoritative for identity/timing so the RTP
        // timestamp is always derived from the capture SOF, regardless of
        // which encoder backend produced the access unit.
        unit.frame_id = unit.meta.frame_id;
        unit.sequence = unit.meta.sequence;
        unit.capture_ts_mono_ns = unit.meta.capture_ts_mono_ns;
        unit.ros_stamp_ns = unit.meta.ros_stamp_ns;
        unit.width = unit.meta.width;
        unit.height = unit.meta.height;
      }
    }
    unit.submit_ts_mono_ns = submit_ns;
    unit.done_ts_mono_ns = done_ns;
    const double latency_ms = static_cast<double>(
      std::max<int64_t>(0, done_ns - offer_ns)) / 1e6;
    bool fallback = false;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      fallback = fallback_active_;
    }
    if (fallback) {
      software_window_latency_ms_.push_back(latency_ms);
      while (software_window_latency_ms_.size() > 240) {
        software_window_latency_ms_.pop_front();
      }
    }
    {
      std::lock_guard<std::mutex> lock(stats_mutex_);
      stats_.frames_encoded++;
      stats_.access_units++;
      stats_.bytes_out += unit.data.size();
      if (unit.keyframe) {
        stats_.keyframes++;
      }
      stats_.latency_ms_last = latency_ms;
      stats_.last_frame_id = unit.frame_id;
      stats_.last_keyframe = unit.keyframe;
      stats_.last_done_ts_mono_ns = done_ns;
      latency_stats_.add(latency_ms);
    }
    dispatchAccessUnit(std::move(unit));
  }
}

void EncodeStage::dispatchAccessUnit(VideoAccessUnit unit)
{
  auto shared = std::make_shared<const VideoAccessUnit>(std::move(unit));
  bool keyframe_needed = false;
  {
    std::lock_guard<std::mutex> lock(outputs_mutex_);
    for (auto & entry : outputs_) {
      if (entry.waiting_for_keyframe && !shared->keyframe) {
        entry.skipped_before_keyframe++;
        continue;
      }
      if (!entry.queue) {
        continue;
      }
      EncodedQueuePushResult result;
      const bool accepted = entry.queue->push(shared, &result);
      if (entry.waiting_for_keyframe && accepted) {
        entry.waiting_for_keyframe = false;
      }
      if (result.keyframe_needed) {
        keyframe_needed = true;
      }
    }
  }
  if (keyframe_needed) {
    requestKeyframe();
  }
}

EncodeStageStats EncodeStage::stats() const
{
  EncodeStageStats out;
  {
    std::lock_guard<std::mutex> lock(stats_mutex_);
    out = stats_;
    out.latency_ms_p50 = latency_stats_.percentile(0.5);
    out.latency_ms_p95 = latency_stats_.percentile(0.95);
    out.latency_ms_max = latency_stats_.max();
  }
  {
    std::lock_guard<std::mutex> lock(input_mutex_);
    out.input_queue_depth = pending_frames_.size();
    out.input_queue_max_depth = input_queue_max_depth_;
  }
  out.pending_submit_depth = pending_submit_depth_.load();
  if (encoder_) {
    out.encoder_in_flight = encoder_->stats().in_flight;
  }
  {
    std::lock_guard<std::mutex> lock(outputs_mutex_);
    out.outputs.reserve(outputs_.size());
    for (const auto & entry : outputs_) {
      EncodeOutputStatus status;
      status.id = entry.id;
      status.name = entry.name;
      status.skipped_before_keyframe = entry.skipped_before_keyframe;
      if (entry.queue) {
        status.queue = entry.queue->stats();
      }
      out.outputs.push_back(std::move(status));
    }
  }
  return out;
}

EncodeStageStatus EncodeStage::status() const
{
  EncodeStageStatus status;
  status.enabled = config_.enabled;
  status.running = running_.load();
  status.scaler_available = scaler_ != nullptr;
  status.scaler_name = scaler_ != nullptr ? scaler_->name() : "";
  if (encoder_) {
    status.encoder_name = encoder_->name();
    status.available = encoder_->is_open();
    status.width = encoder_->width();
    status.height = encoder_->height();
    status.encoder = encoder_->stats();
  }
  {
    std::lock_guard<std::mutex> lock(stats_mutex_);
    status.config = active_config_;
  }
  {
    std::lock_guard<std::mutex> lock(error_mutex_);
    status.error = last_error_;
  }
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    status.fallback_active = fallback_active_;
    status.manual_hold = manual_hold_;
    status.primary_error = primary_error_;
    status.software_profile_index = software_profile_index_;
    status.fallback_switches = fallback_switches_;
    status.primary_recoveries = primary_recoveries_;
    status.primary_probe_successes = primary_probe_successes_;
    status.primary_probe_failures = primary_probe_failures_;
  }
  if (scaler_) {
    const VideoScalerStatus scaler_status = scaler_->status();
    status.scaler_hardware_active = scaler_status.hardware_active;
    status.scaler_fallback = scaler_status.fallback_active;
    status.scaler_manual_hold = scaler_status.manual_hold;
    status.scaler_error = scaler_status.error;
  }
  status.stats = stats();
  return status;
}
}  // namespace robot_webrtc::av
