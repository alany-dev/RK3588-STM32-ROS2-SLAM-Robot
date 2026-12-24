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
#include "robot_webrtc/av/eis/eis_stabilizer.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace robot_webrtc::av
{
EisStabilizer::EisStabilizer(
  EisStabilizerConfig config, const EisCalibration & calibration)
: config_(config), calibration_(calibration)
{
  if (config_.warp_rows < 1) {
    config_.warp_rows = 1;
  }
  if (config_.warp_rows > kMaxEisWarpRows) {
    config_.warp_rows = static_cast<uint32_t>(kMaxEisWarpRows);
  }
  Mat3 inverse;
  if (mat3_invert(calibration_.k_stab, inverse)) {
    k_stab_inv_ = inverse;
  }
}

void EisStabilizer::reset()
{
  initialized_ = false;
  c_state_ = mat3_identity();
  c_ref_ = mat3_identity();
  state_ts_ns_ = 0;
  last_ref_ts_ns_ = 0;
}

void EisStabilizer::build_timeline(
  const std::vector<ImuSample> & samples,
  std::vector<TimedGyro> & timeline) const
{
  timeline.clear();
  timeline.reserve(samples.size());
  const double bias[3] = {
    calibration_.gyro_bias_dps[0],
    calibration_.gyro_bias_dps[1],
    calibration_.gyro_bias_dps[2]};
  const int64_t offset_ns =
    static_cast<int64_t>(std::llround(calibration_.time_offset_sec * 1e9));
  constexpr double kDegToRad = 3.14159265358979323846 / 180.0;
  for (const auto & sample : samples) {
    const int64_t cam_ts = sample.ts_mono_ns - offset_ns;
    if (!timeline.empty() && cam_ts <= timeline.back().cam_ts_ns) {
      continue;
    }
    const double gyro[3] = {
      (sample.gyro_dps[0] - bias[0]) * kDegToRad,
      (sample.gyro_dps[1] - bias[1]) * kDegToRad,
      (sample.gyro_dps[2] - bias[2]) * kDegToRad};
    double omega[3] = {0.0, 0.0, 0.0};
    mat3_vec(calibration_.r_optical_imu, gyro, omega);
    TimedGyro entry;
    entry.cam_ts_ns = cam_ts;
    entry.raw_ts_ns = sample.ts_mono_ns;
    entry.omega_rad[0] = omega[0];
    entry.omega_rad[1] = omega[1];
    entry.omega_rad[2] = omega[2];
    timeline.push_back(entry);
  }
}

bool EisStabilizer::omega_at(
  const std::vector<TimedGyro> & timeline, int64_t cam_ts_ns,
  double omega_rad[3]) const
{
  if (timeline.empty()) {
    return false;
  }
  const int64_t max_gap = std::max<int64_t>(1, config_.max_sample_gap_ns);
  auto it = std::lower_bound(
    timeline.begin(), timeline.end(), cam_ts_ns,
    [](const TimedGyro & sample, int64_t ts) {return sample.cam_ts_ns < ts;});
  if (it == timeline.begin()) {
    if (it->cam_ts_ns - cam_ts_ns > max_gap) {
      return false;
    }
    omega_rad[0] = it->omega_rad[0];
    omega_rad[1] = it->omega_rad[1];
    omega_rad[2] = it->omega_rad[2];
    return true;
  }
  if (it == timeline.end()) {
    const TimedGyro & last = timeline.back();
    if (cam_ts_ns - last.cam_ts_ns > max_gap) {
      return false;
    }
    omega_rad[0] = last.omega_rad[0];
    omega_rad[1] = last.omega_rad[1];
    omega_rad[2] = last.omega_rad[2];
    return true;
  }
  const TimedGyro & after = *it;
  const TimedGyro & before = *(it - 1);
  if (after.cam_ts_ns - before.cam_ts_ns > max_gap) {
    return false;
  }
  const double span = static_cast<double>(after.cam_ts_ns - before.cam_ts_ns);
  if (span <= 0.0) {
    omega_rad[0] = before.omega_rad[0];
    omega_rad[1] = before.omega_rad[1];
    omega_rad[2] = before.omega_rad[2];
    return true;
  }
  const double alpha = static_cast<double>(cam_ts_ns - before.cam_ts_ns) / span;
  for (int i = 0; i < 3; ++i) {
    omega_rad[i] = before.omega_rad[i] + alpha * (after.omega_rad[i] - before.omega_rad[i]);
  }
  return true;
}

bool EisStabilizer::integrate_rotation(
  Mat3 & rotation, int64_t from_ns, int64_t to_ns,
  const std::vector<TimedGyro> & timeline) const
{
  if (to_ns < from_ns) {
    return false;
  }
  if (to_ns == from_ns) {
    return true;
  }
  const int64_t max_gap = std::max<int64_t>(1, config_.max_sample_gap_ns);
  std::vector<int64_t> times;
  times.reserve(16);
  times.push_back(from_ns);
  for (const auto & sample : timeline) {
    if (sample.cam_ts_ns > from_ns && sample.cam_ts_ns < to_ns) {
      times.push_back(sample.cam_ts_ns);
    }
  }
  times.push_back(to_ns);
  for (size_t i = 0; i + 1 < times.size(); ++i) {
    const int64_t a = times[i];
    const int64_t b = times[i + 1];
    if (b - a > max_gap) {
      return false;
    }
    if (b == a) {
      continue;
    }
    double omega_a[3] = {};
    double omega_b[3] = {};
    if (!omega_at(timeline, a, omega_a) || !omega_at(timeline, b, omega_b)) {
      return false;
    }
    double mean[3] = {
      0.5 * (omega_a[0] + omega_b[0]),
      0.5 * (omega_a[1] + omega_b[1]),
      0.5 * (omega_a[2] + omega_b[2])};
    const double dt_s = static_cast<double>(b - a) / 1e9;
    rotation = mat3_multiply(rotation, mat3_exp_rotation(mean, dt_s));
  }
  mat3_orthonormalize(rotation);
  return true;
}

bool EisStabilizer::plan_frame(
  const std::vector<ImuSample> & samples, int64_t frame_sof_ns,
  EisWarpPlan & plan, std::string & error)
{
  plan = EisWarpPlan{};
  error.clear();
  std::vector<TimedGyro> timeline;
  build_timeline(samples, timeline);
  if (timeline.empty()) {
    error = "imu_no_samples";
    return false;
  }
  const int64_t readout_ns =
    static_cast<int64_t>(std::llround(calibration_.readout_time_ms * 1e6));

  if (!initialized_) {
    initialized_ = true;
    c_state_ = mat3_identity();
    c_ref_ = mat3_identity();
    state_ts_ns_ = frame_sof_ns;
    last_ref_ts_ns_ = frame_sof_ns;
  }
  if (frame_sof_ns < state_ts_ns_) {
    error = "non_monotonic_frame_timestamp";
    return false;
  }
  if (!integrate_rotation(c_state_, state_ts_ns_, frame_sof_ns, timeline)) {
    error = "imu_gap";
    return false;
  }
  state_ts_ns_ = frame_sof_ns;

  const int64_t ref_dt_ns = frame_sof_ns - last_ref_ts_ns_;
  if (ref_dt_ns > 0) {
    double alpha = 1.0;
    if (config_.stabilization_tau_s > 1e-9) {
      alpha = 1.0 - std::exp(
        -static_cast<double>(ref_dt_ns) / 1e9 / config_.stabilization_tau_s);
    }
    alpha = std::clamp(alpha, 0.0, 1.0);
    const Quat ref_q = quat_from_mat3(c_ref_);
    const Quat state_q = quat_from_mat3(c_state_);
    c_ref_ = mat3_from_quat(quat_slerp(ref_q, state_q, alpha));
    mat3_orthonormalize(c_ref_);
    last_ref_ts_ns_ = frame_sof_ns;
  }

  const Mat3 r_virtual_sof = mat3_multiply(mat3_transpose(c_state_), c_ref_);

  const uint32_t src_w = calibration_.source_width;
  const uint32_t src_h = calibration_.source_height;
  const uint32_t out_w = calibration_.stabilized_width;
  const uint32_t out_h = calibration_.stabilized_height;
  if (src_w == 0 || src_h == 0 || out_w == 0 || out_h == 0 ||
    out_w > src_w || out_h > src_h || (out_w % 2) != 0 || (out_h % 2) != 0)
  {
    error = "invalid_calibration_geometry";
    return false;
  }
  const uint32_t crop_x = (src_w - out_w) / 2;
  const uint32_t crop_y = (src_h - out_h) / 2;

  plan.input_width = src_w;
  plan.input_height = src_h;
  plan.output_width = out_w;
  plan.output_height = out_h;
  plan.output_stride = out_w;
  plan.output_aligned_height = (out_h + 15u) & ~15u;
  plan.output_uv_offset = plan.output_stride * plan.output_aligned_height;
  plan.intrinsics = calibration_.intrinsics();
  plan.source_crop = CropRect{crop_x, crop_y, out_w, out_h};
  plan.k_stab = calibration_.k_stab;
  plan.virtual_rotation = r_virtual_sof;
  plan.readout_time_ns = readout_ns;
  plan.lookahead_frames = static_cast<uint32_t>(std::max<int64_t>(0, config_.lookahead_frames));

  const uint32_t rows = std::clamp<uint32_t>(config_.warp_rows, 1, kMaxEisWarpRows);
  plan.rows = rows;
  for (uint32_t row = 0; row < rows; ++row) {
    const double out_y = rows == 1 ?
      (static_cast<double>(out_h) - 1.0) * 0.5 :
      (static_cast<double>(out_h) - 1.0) * static_cast<double>(row) /
      static_cast<double>(rows - 1);
    const double source_y = static_cast<double>(crop_y) + out_y;
    const double fraction = std::clamp(
      source_y / static_cast<double>(src_h), 0.0, 1.0);
    const double dt_s = calibration_.readout_top_to_bottom() ?
      fraction * static_cast<double>(readout_ns) :
      (1.0 - fraction) * static_cast<double>(readout_ns);
    const int64_t row_ts = frame_sof_ns + static_cast<int64_t>(std::llround(dt_s));
    Mat3 c_row = c_state_;
    if (row_ts > frame_sof_ns &&
      !integrate_rotation(c_row, frame_sof_ns, row_ts, timeline))
    {
      error = "imu_gap";
      return false;
    }
    plan.row_matrices[row] = mat3_multiply(
      mat3_transpose(c_row), mat3_multiply(c_ref_, k_stab_inv_));
  }

  const Mat3 k_matrix = calibration_.intrinsics_matrix();
  Mat3 homography = mat3_multiply(
    k_matrix, mat3_multiply(r_virtual_sof, k_stab_inv_));
  if (std::fabs(homography[8]) > 1e-12) {
    const double inv = 1.0 / homography[8];
    for (double & value : homography) {
      value *= inv;
    }
  }
  plan.matrix = homography;

  // Nearest raw gyro timestamp for traceability in FrameMeta.
  int64_t best_distance = std::numeric_limits<int64_t>::max();
  for (const auto & sample : timeline) {
    const int64_t distance = std::llabs(sample.cam_ts_ns - frame_sof_ns);
    if (distance < best_distance) {
      best_distance = distance;
      plan.imu_sample_ts_mono_ns = sample.raw_ts_ns;
    }
  }

  const int64_t frame_end_ns = frame_sof_ns + readout_ns;
  if (frame_end_ns > state_ts_ns_) {
    if (!integrate_rotation(c_state_, state_ts_ns_, frame_end_ns, timeline)) {
      error = "imu_gap";
      return false;
    }
    state_ts_ns_ = frame_end_ns;
  }
  plan.valid = true;
  return true;
}
}  // namespace robot_webrtc::av
