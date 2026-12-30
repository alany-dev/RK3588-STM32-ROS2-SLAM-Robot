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
#include <gtest/gtest.h>

#include <cmath>
#include <string>
#include <vector>

#include "eis_test_support.hpp"
#include "robot_webrtc/av/eis/eis_stabilizer.hpp"

namespace
{
using robot_webrtc::av::EisCalibration;
using robot_webrtc::av::EisStabilizer;
using robot_webrtc::av::EisStabilizerConfig;
using robot_webrtc::av::EisWarpPlan;
using robot_webrtc::av::ImuSample;
using robot_webrtc::av::mat3_exp_rotation;
using robot_webrtc::av::project_distorted_pixel;

EisCalibration make_calibration(bool bottom_to_top = false)
{
  const std::string json = robot_webrtc::av::test::complete_calibration_json();
  std::string modified = json;
  if (bottom_to_top) {
    const std::string top = "\"readout_direction\": \"top_to_bottom\"";
    const size_t pos = modified.find(top);
    if (pos != std::string::npos) {
      modified.replace(pos, top.size(), "\"readout_direction\": \"bottom_to_top\"");
    }
  }
  auto load = robot_webrtc::av::parse_eis_calibration_text(modified);
  return load.calibration;
}

std::vector<ImuSample> make_samples(
  int64_t start_ns, int64_t end_ns, double gyro_dps[3], int64_t step_ns = 1'700'000)
{
  std::vector<ImuSample> samples;
  for (int64_t ts = start_ns; ts <= end_ns; ts += step_ns) {
    ImuSample sample;
    sample.ts_mono_ns = ts;
    sample.gyro_dps[0] = gyro_dps[0];
    sample.gyro_dps[1] = gyro_dps[1];
    sample.gyro_dps[2] = gyro_dps[2];
    samples.push_back(sample);
  }
  return samples;
}

EisStabilizerConfig config_with_tau(double tau_s = 0.5)
{
  EisStabilizerConfig config;
  config.stabilization_tau_s = tau_s;
  config.warp_rows = 9;
  config.max_sample_gap_ns = 20'000'000;
  return config;
}

TEST(EisStabilizer, StaticGyroProducesCropOnlyWarp)
{
  const EisCalibration calibration = make_calibration();
  double zero[3] = {0.0, 0.0, 0.0};
  const auto samples = make_samples(1'000'000'000LL, 2'000'000'000LL, zero);
  EisStabilizer stabilizer(config_with_tau(), calibration);
  EisWarpPlan plan;
  std::string error;
  ASSERT_TRUE(stabilizer.plan_frame(samples, 1'500'000'000LL, plan, error)) << error;
  EXPECT_TRUE(plan.valid);
  EXPECT_EQ(plan.rows, 9u);
  EXPECT_EQ(plan.output_width, 1536u);
  EXPECT_EQ(plan.output_height, 864u);
  EXPECT_EQ(plan.lookahead_frames, 0u);
  EXPECT_EQ(plan.source_crop.x, 192u);
  EXPECT_EQ(plan.source_crop.y, 108u);
  const double center[3] = {768.0, 432.0, 1.0};
  for (uint32_t row = 0; row < plan.rows; ++row) {
    double ray[3];
    robot_webrtc::av::mat3_vec(plan.row_matrices[row], center, ray);
    double px = 0.0;
    double py = 0.0;
    ASSERT_TRUE(project_distorted_pixel(plan.intrinsics, ray, px, py));
    EXPECT_NEAR(px, 960.0, 1e-6);
    EXPECT_NEAR(py, 540.0, 1e-6);
    double edge[3] = {0.0, 0.0, 1.0};
    robot_webrtc::av::mat3_vec(plan.row_matrices[row], edge, ray);
    ASSERT_TRUE(project_distorted_pixel(plan.intrinsics, ray, px, py));
    EXPECT_NEAR(px, 192.0, 1e-6);
    EXPECT_NEAR(py, 108.0, 1e-6);
  }
  // Virtual rotation is identity for the first static frame.
  for (int i = 0; i < 9; ++i) {
    EXPECT_NEAR(plan.virtual_rotation[i], (i % 4 == 0) ? 1.0 : 0.0, 1e-9);
  }
}

TEST(EisStabilizer, ConstantRotationIsCounterRotatedAndVariesPerRow)
{
  const EisCalibration calibration = make_calibration();
  const double omega_rad_s = 0.1;
  const double gyro_dps = omega_rad_s * 180.0 / 3.14159265358979323846;
  double gyro[3] = {0.0, 0.0, gyro_dps};
  const auto samples = make_samples(1'000'000'000LL, 2'100'000'000LL, gyro);
  EisStabilizer stabilizer(config_with_tau(1e9), calibration);
  EisWarpPlan first;
  std::string error;
  ASSERT_TRUE(stabilizer.plan_frame(samples, 1'500'000'000LL, first, error)) << error;
  EisWarpPlan second;
  ASSERT_TRUE(stabilizer.plan_frame(samples, 1'533'000'000LL, second, error)) << error;

  // The first frame advanced the state through its 8 ms readout, and the
  // second SOF is 25 ms later: 33 ms of integrated rotation total.
  const double expected_dt_s = 0.033;
  const double omega[3] = {0.0, 0.0, -omega_rad_s};
  const auto expected = mat3_exp_rotation(omega, expected_dt_s);
  for (int i = 0; i < 9; ++i) {
    EXPECT_NEAR(second.virtual_rotation[i], expected[i], 1e-6);
  }
  bool row_differs = false;
  for (int i = 0; i < 9; ++i) {
    if (std::fabs(second.row_matrices[0][i] - second.row_matrices[8][i]) > 1e-9) {
      row_differs = true;
    }
  }
  EXPECT_TRUE(row_differs);
}

TEST(EisStabilizer, AppliesTimeOffsetToGyroAlignment)
{
  const EisCalibration calibration = make_calibration();
  const double omega_rad_s = 0.1;
  const double gyro_dps = omega_rad_s * 180.0 / 3.14159265358979323846;
  double gyro[3] = {0.0, 0.0, gyro_dps};
  auto samples = make_samples(1'000'000'000LL, 2'100'000'000LL, gyro);
  EisStabilizer plain(config_with_tau(1e9), calibration);
  EisWarpPlan plan_plain;
  std::string error;
  ASSERT_TRUE(plain.plan_frame(samples, 1'500'000'000LL, plan_plain, error)) << error;
  ASSERT_TRUE(plain.plan_frame(samples, 1'533'000'000LL, plan_plain, error)) << error;

  EisCalibration shifted = calibration;
  shifted.time_offset_sec = 0.05;
  const int64_t offset_ns = 50'000'000;
  for (auto & sample : samples) {
    sample.ts_mono_ns += offset_ns;
  }
  EisStabilizer with_offset(config_with_tau(1e9), shifted);
  EisWarpPlan plan_offset;
  ASSERT_TRUE(
    with_offset.plan_frame(
      samples, 1'500'000'000LL, plan_offset, error)) << error;
  ASSERT_TRUE(
    with_offset.plan_frame(
      samples, 1'533'000'000LL, plan_offset, error)) << error;
  for (int i = 0; i < 9; ++i) {
    EXPECT_NEAR(plan_offset.virtual_rotation[i], plan_plain.virtual_rotation[i], 1e-6);
  }
}

TEST(EisStabilizer, FailsOnImuGap)
{
  const EisCalibration calibration = make_calibration();
  double zero[3] = {0.0, 0.0, 0.0};
  const auto samples = make_samples(1'000'000'000LL, 1'100'000'000LL, zero);
  EisStabilizer stabilizer(config_with_tau(), calibration);
  EisWarpPlan plan;
  std::string error;
  EXPECT_FALSE(stabilizer.plan_frame(samples, 1'500'000'000LL, plan, error));
  EXPECT_FALSE(error.empty());
  EXPECT_FALSE(plan.valid);
}

TEST(EisStabilizer, ReadoutDirectionChangesRowTiming)
{
  const double omega_rad_s = 0.1;
  const double gyro_dps = omega_rad_s * 180.0 / 3.14159265358979323846;
  double gyro[3] = {0.0, 0.0, gyro_dps};
  const auto samples = make_samples(1'000'000'000LL, 2'100'000'000LL, gyro);
  const EisCalibration top_calibration = make_calibration(false);
  const EisCalibration bottom_calibration = make_calibration(true);
  EisStabilizer top(config_with_tau(1e9), top_calibration);
  EisStabilizer bottom(config_with_tau(1e9), bottom_calibration);
  EisWarpPlan top_plan;
  EisWarpPlan bottom_plan;
  std::string error;
  ASSERT_TRUE(top.plan_frame(samples, 1'500'000'000LL, top_plan, error)) << error;
  ASSERT_TRUE(top.plan_frame(samples, 1'533'000'000LL, top_plan, error)) << error;
  ASSERT_TRUE(bottom.plan_frame(samples, 1'500'000'000LL, bottom_plan, error)) << error;
  ASSERT_TRUE(bottom.plan_frame(samples, 1'533'000'000LL, bottom_plan, error)) << error;
  double diff = 0.0;
  for (int i = 0; i < 9; ++i) {
    diff += std::fabs(top_plan.row_matrices[0][i] - bottom_plan.row_matrices[0][i]);
  }
  EXPECT_GT(diff, 1e-6);
}
}  // namespace
