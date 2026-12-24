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
#include <vector>

#include "robot_webrtc/av/eis/eis_calibration.hpp"
#include "robot_webrtc/av/eis/eis_math.hpp"
#include "robot_webrtc/av/eis/imu.hpp"
#include "robot_webrtc/av/frame/frame_meta.hpp"

namespace robot_webrtc::av
{
constexpr size_t kMaxEisWarpRows = 16;

struct EisStabilizerConfig
{
  // Exponential time constant of the reference orientation.  Relative
  // stabilization only: slow pans are followed, jitter is counter-rotated.
  double stabilization_tau_s = 0.5;
  uint32_t warp_rows = 9;
  int64_t max_sample_gap_ns = 20'000'000;
  int64_t lookahead_frames = 0;
};

// Per-frame geometric plan consumed by the GPU backend and written into
// FrameMeta.  row_matrices map output pixel homogeneous coordinates to
// normalized source-camera rays (before lens distortion and K projection).
struct EisWarpPlan
{
  bool valid = false;
  uint32_t input_width = 0;
  uint32_t input_height = 0;
  uint32_t input_stride = 0;
  uint32_t input_uv_offset = 0;
  uint32_t output_width = 0;
  uint32_t output_height = 0;
  uint32_t output_stride = 0;
  uint32_t output_aligned_height = 0;
  uint32_t output_uv_offset = 0;
  CameraIntrinsics intrinsics;
  CropRect source_crop;
  uint32_t rows = 0;
  Mat3 row_matrices[kMaxEisWarpRows];
  Mat3 virtual_rotation = mat3_identity();
  Mat3 k_stab = mat3_identity();
  Mat3 matrix = mat3_identity();
  int64_t imu_sample_ts_mono_ns = 0;
  int64_t readout_time_ns = 0;
  uint32_t lookahead_frames = 0;
};

// Integrates bias-corrected, optical-frame gyro samples into a 3-DOF camera
// orientation, derives the per-row rolling-shutter warp for each frame and
// anchors stabilization to a slowly-following reference orientation.  The
// calibration time offset follows the ticket-02 record convention:
// camera_time = gyro_timestamp - time_offset_sec.
class EisStabilizer
{
public:
  EisStabilizer(
    EisStabilizerConfig config, const EisCalibration & calibration);

  void reset();
  bool initialized() const {return initialized_;}

  bool plan_frame(
    const std::vector<ImuSample> & samples, int64_t frame_sof_ns,
    EisWarpPlan & plan, std::string & error);

  const Mat3 & state_rotation() const {return c_state_;}
  const Mat3 & reference_rotation() const {return c_ref_;}

private:
  struct TimedGyro
  {
    int64_t cam_ts_ns = 0;
    int64_t raw_ts_ns = 0;
    double omega_rad[3] = {0.0, 0.0, 0.0};
  };

  void build_timeline(
    const std::vector<ImuSample> & samples,
    std::vector<TimedGyro> & timeline) const;
  bool omega_at(
    const std::vector<TimedGyro> & timeline, int64_t cam_ts_ns,
    double omega_rad[3]) const;
  bool integrate_rotation(
    Mat3 & rotation, int64_t from_ns, int64_t to_ns,
    const std::vector<TimedGyro> & timeline) const;

  EisStabilizerConfig config_;
  EisCalibration calibration_;
  Mat3 k_stab_inv_ = mat3_identity();
  Mat3 c_state_ = mat3_identity();
  Mat3 c_ref_ = mat3_identity();
  int64_t state_ts_ns_ = 0;
  int64_t last_ref_ts_ns_ = 0;
  bool initialized_ = false;
};
}  // namespace robot_webrtc::av
