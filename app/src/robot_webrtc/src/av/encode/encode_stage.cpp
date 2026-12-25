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
#include <utility>

namespace robot_webrtc::av
{
namespace
{
constexpr int64_t kDrainOnStopNs = 100'000'000LL;
constexpr int64_t kGeometryDrainTimeoutNs = 50'000'000LL;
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
  active_config_ = config_.encoder;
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
  if (!encoder_) {
    error = "video encoder unavailable";
    {
      std::lock_guard<std::mutex> lock(error_mutex_);
      last_error_ = error;
    }
    return false;
  }
  std::string open_error;
  if (!encoder_->open(config_.encoder, open_error)) {
    error = open_error.empty() ? "video encoder open failed" : open_error;
    {
      std::lock_guard<std::mutex> lock(error_mutex_);
      last_error_ = error;
    }
    return false;
  }
  {
    std::lock_guard<std::mutex> lock(stats_mutex_);
    active_config_ = config_.encoder;
  }
  started_ = true;
  running_.store(true);
  worker_thread_ = std::thread([this]() {loop();});
  return true;
}

void EncodeStage::stop()
{
  running_.store(false);
  input_cv_.notify_all();
  if (worker_thread_.joinable()) {
    worker_thread_.join();
  }
  if (encoder_) {
    encoder_->close();
  }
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
  while (running_.load()) {
    drainEncoder();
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
    return;
  }
  if (keyframe_request_pending_.exchange(false)) {
    encoder_->requestKeyframe();
    std::lock_guard<std::mutex> lock(stats_mutex_);
    stats_.idr_requests_applied++;
  }
  FrameLease submit_lease = frame.lease;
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
  if (!encoder_->putFrame(submit_lease, error)) {
    {
      std::lock_guard<std::mutex> lock(error_mutex_);
      last_error_ = error.empty() ? "video encoder putFrame failed" : error;
    }
    {
      std::lock_guard<std::mutex> lock(stats_mutex_);
      stats_.put_failures++;
      stats_.keyframe_requests++;
    }
    keyframe_request_pending_.store(true);
    return;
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
  status.stats = stats();
  return status;
}
}  // namespace robot_webrtc::av
