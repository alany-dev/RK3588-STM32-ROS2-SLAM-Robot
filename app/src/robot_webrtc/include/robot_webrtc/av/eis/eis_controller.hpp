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

#include <cstdint>
#include <string>

#include "robot_webrtc/av/eis/imu.hpp"

namespace robot_webrtc::av
{
enum class EisBypassReason
{
  kNone,
  kDisabledByParameter,
  kCalibrationFileMissing,
  kCalibrationInvalid,
  kCalibrationIncomplete,
  kCalibrationMismatch,
  kImuDeviceUnavailable,
  kImuNoSamples,
  kImuRateLow,
  kImuDropped,
  kGpuUnavailable,
  kGpuInitFailed,
  kGpuWarpFailed,
  kOutputPoolUnavailable,
  kImuGapInFrame,
  kRecovering,
  kManualHold,
};

const char * eis_bypass_reason_name(EisBypassReason reason);

struct EisControllerConfig
{
  bool requested = true;
  bool calibration_ready = false;
  EisBypassReason calibration_reason = EisBypassReason::kCalibrationFileMissing;
  bool gpu_available = false;
  EisBypassReason gpu_reason = EisBypassReason::kGpuInitFailed;
  bool output_available = true;
  double min_imu_rate_hz = 200.0;
  int64_t imu_timeout_ns = 200'000'000;
  int64_t recovery_stable_ns = 2'000'000'000;
};

struct EisDecision
{
  bool active = false;
  EisBypassReason reason = EisBypassReason::kNone;
  bool transitioned = false;
};

struct EisControllerStatus
{
  bool requested = true;
  bool active = false;
  EisBypassReason reason = EisBypassReason::kDisabledByParameter;
  bool calibration_ready = false;
  EisBypassReason calibration_reason = EisBypassReason::kCalibrationFileMissing;
  bool gpu_available = false;
  EisBypassReason gpu_reason = EisBypassReason::kGpuInitFailed;
  bool output_available = true;
  uint64_t transitions_to_active = 0;
  uint64_t transitions_to_bypass = 0;
  int64_t last_transition_ns = 0;
  int64_t good_since_ns = 0;
  ImuHealth last_imu;
};

// Determines whether a frame may run through EIS.  Failures take effect
// immediately; restoring EIS requires every prerequisite to stay good for
// recovery_stable_ns, so a marginal IMU or GPU cannot flap the pipeline.
class EisController
{
public:
  explicit EisController(const EisControllerConfig & config = EisControllerConfig());

  void configure(const EisControllerConfig & config, int64_t now_ns);
  void set_calibration(bool ready, EisBypassReason reason, int64_t now_ns);
  void set_gpu(bool available, EisBypassReason reason, int64_t now_ns);
  void set_output_available(bool available);
  EisDecision evaluate(const ImuHealth & imu, int64_t now_ns);
  EisControllerStatus status() const;
  bool active() const {return active_;}

private:
  EisBypassReason condition_reason(const ImuHealth & imu) const;

  EisControllerConfig config_;
  bool active_ = false;
  EisBypassReason reason_ = EisBypassReason::kDisabledByParameter;
  int64_t good_since_ns_ = 0;
  int64_t last_transition_ns_ = 0;
  uint64_t transitions_to_active_ = 0;
  uint64_t transitions_to_bypass_ = 0;
  ImuHealth last_imu_;
};
}  // namespace robot_webrtc::av
