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
#include "robot_webrtc/av/eis/eis_controller.hpp"

#include <utility>

namespace robot_webrtc::av
{
const char * eis_bypass_reason_name(EisBypassReason reason)
{
  switch (reason) {
    case EisBypassReason::kNone: return "none";
    case EisBypassReason::kDisabledByParameter: return "disabled_by_parameter";
    case EisBypassReason::kCalibrationFileMissing: return "calibration_file_missing";
    case EisBypassReason::kCalibrationInvalid: return "calibration_invalid";
    case EisBypassReason::kCalibrationIncomplete: return "calibration_incomplete";
    case EisBypassReason::kCalibrationMismatch: return "calibration_version_mismatch";
    case EisBypassReason::kImuDeviceUnavailable: return "imu_device_unavailable";
    case EisBypassReason::kImuNoSamples: return "imu_no_samples";
    case EisBypassReason::kImuRateLow: return "imu_rate_low";
    case EisBypassReason::kImuDropped: return "imu_dropped";
    case EisBypassReason::kGpuUnavailable: return "gpu_unavailable";
    case EisBypassReason::kGpuInitFailed: return "gpu_init_failed";
    case EisBypassReason::kGpuWarpFailed: return "gpu_warp_failed";
    case EisBypassReason::kOutputPoolUnavailable: return "output_pool_unavailable";
    case EisBypassReason::kImuGapInFrame: return "imu_gap_in_frame";
    case EisBypassReason::kRecovering: return "recovering";
    case EisBypassReason::kManualHold: return "manual_hold";
  }
  return "unknown";
}

EisController::EisController(const EisControllerConfig & config)
: config_(config)
{
}

void EisController::configure(const EisControllerConfig & config, int64_t now_ns)
{
  config_ = config;
  active_ = false;
  good_since_ns_ = 0;
  last_transition_ns_ = 0;
  transitions_to_active_ = 0;
  transitions_to_bypass_ = 0;
  last_imu_ = ImuHealth{};
  const EisDecision decision = evaluate(ImuHealth{}, now_ns);
  reason_ = decision.reason;
}

void EisController::set_calibration(
  bool ready, EisBypassReason reason, int64_t now_ns)
{
  config_.calibration_ready = ready;
  config_.calibration_reason = reason;
  if (!ready && active_) {
    active_ = false;
    transitions_to_bypass_++;
    last_transition_ns_ = now_ns;
  }
}

void EisController::set_gpu(bool available, EisBypassReason reason, int64_t now_ns)
{
  config_.gpu_available = available;
  config_.gpu_reason = reason;
  if (!available && active_) {
    active_ = false;
    transitions_to_bypass_++;
    last_transition_ns_ = now_ns;
  }
}

void EisController::set_output_available(bool available)
{
  config_.output_available = available;
}

EisBypassReason EisController::condition_reason(const ImuHealth & imu) const
{
  if (!config_.requested) {
    return EisBypassReason::kDisabledByParameter;
  }
  if (!config_.calibration_ready) {
    return config_.calibration_reason;
  }
  if (!config_.output_available) {
    return EisBypassReason::kOutputPoolUnavailable;
  }
  if (!config_.gpu_available) {
    return config_.gpu_reason;
  }
  if (!imu.device_open) {
    return imu.samples > 0 ? EisBypassReason::kImuDropped :
           EisBypassReason::kImuDeviceUnavailable;
  }
  if (imu.samples == 0) {
    return EisBypassReason::kImuNoSamples;
  }
  if (imu.last_sample_age_ns > config_.imu_timeout_ns) {
    return EisBypassReason::kImuDropped;
  }
  if (!imu.healthy || imu.rate_hz < config_.min_imu_rate_hz) {
    return EisBypassReason::kImuRateLow;
  }
  return EisBypassReason::kNone;
}

EisDecision EisController::evaluate(const ImuHealth & imu, int64_t now_ns)
{
  last_imu_ = imu;
  const EisBypassReason condition = condition_reason(imu);
  const bool conditions_good = condition == EisBypassReason::kNone;
  EisDecision decision;
  if (conditions_good) {
    if (active_) {
      reason_ = EisBypassReason::kNone;
      decision.active = true;
      decision.reason = EisBypassReason::kNone;
      return decision;
    }
    if (good_since_ns_ == 0) {
      good_since_ns_ = now_ns;
    }
    if (now_ns - good_since_ns_ >= config_.recovery_stable_ns) {
      active_ = true;
      transitions_to_active_++;
      last_transition_ns_ = now_ns;
      good_since_ns_ = 0;
      reason_ = EisBypassReason::kNone;
      decision.active = true;
      decision.reason = EisBypassReason::kNone;
      decision.transitioned = true;
      return decision;
    }
    reason_ = EisBypassReason::kRecovering;
    decision.active = false;
    decision.reason = reason_;
    return decision;
  }
  good_since_ns_ = 0;
  if (active_) {
    active_ = false;
    transitions_to_bypass_++;
    last_transition_ns_ = now_ns;
    decision.transitioned = true;
  }
  reason_ = condition;
  decision.active = false;
  decision.reason = reason_;
  return decision;
}

EisControllerStatus EisController::status() const
{
  EisControllerStatus status;
  status.requested = config_.requested;
  status.active = active_;
  status.reason = reason_;
  status.calibration_ready = config_.calibration_ready;
  status.calibration_reason = config_.calibration_reason;
  status.gpu_available = config_.gpu_available;
  status.gpu_reason = config_.gpu_reason;
  status.output_available = config_.output_available;
  status.transitions_to_active = transitions_to_active_;
  status.transitions_to_bypass = transitions_to_bypass_;
  status.last_transition_ns = last_transition_ns_;
  status.good_since_ns = good_since_ns_;
  status.last_imu = last_imu_;
  return status;
}
}  // namespace robot_webrtc::av
