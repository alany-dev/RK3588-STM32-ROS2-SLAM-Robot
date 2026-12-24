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

#include "robot_webrtc/av/eis/eis_controller.hpp"

namespace
{
using robot_webrtc::av::EisBypassReason;
using robot_webrtc::av::EisController;
using robot_webrtc::av::EisControllerConfig;
using robot_webrtc::av::ImuHealth;

ImuHealth healthy_imu(double rate_hz = 588.0, int64_t age_ns = 2'000'000)
{
  ImuHealth imu;
  imu.device_open = true;
  imu.healthy = true;
  imu.rate_hz = rate_hz;
  imu.rate_span_ns = 400'000'000;
  imu.last_sample_age_ns = age_ns;
  imu.samples = 300;
  return imu;
}

EisControllerConfig ready_config(int64_t recovery_ns = 1'000'000'000)
{
  EisControllerConfig config;
  config.requested = true;
  config.calibration_ready = true;
  config.calibration_reason = EisBypassReason::kNone;
  config.gpu_available = true;
  config.gpu_reason = EisBypassReason::kNone;
  config.output_available = true;
  config.min_imu_rate_hz = 200.0;
  config.imu_timeout_ns = 200'000'000;
  config.recovery_stable_ns = recovery_ns;
  return config;
}

TEST(EisController, DisabledByParameter)
{
  EisControllerConfig config = ready_config();
  config.requested = false;
  EisController controller(config);
  const auto decision = controller.evaluate(healthy_imu(), 1'000'000'000LL);
  EXPECT_FALSE(decision.active);
  EXPECT_EQ(decision.reason, EisBypassReason::kDisabledByParameter);
  EXPECT_EQ(
    std::string(robot_webrtc::av::eis_bypass_reason_name(decision.reason)),
    "disabled_by_parameter");
}

TEST(EisController, MissingCalibrationBypassesEvenWithHealthyImu)
{
  EisControllerConfig config = ready_config();
  config.calibration_ready = false;
  config.calibration_reason = EisBypassReason::kCalibrationIncomplete;
  EisController controller(config);
  const auto decision = controller.evaluate(healthy_imu(), 1'000'000'000LL);
  EXPECT_FALSE(decision.active);
  EXPECT_EQ(decision.reason, EisBypassReason::kCalibrationIncomplete);
}

TEST(EisController, EnablesAfterRecoveryWindowAndBypassesImmediately)
{
  EisController controller(ready_config(1'000'000'000LL));
  const auto imu = healthy_imu();
  const int64_t start = 1'000'000'000LL;
  auto decision = controller.evaluate(imu, start);
  EXPECT_FALSE(decision.active);
  EXPECT_EQ(decision.reason, EisBypassReason::kRecovering);
  decision = controller.evaluate(imu, start + 500'000'000LL);
  EXPECT_FALSE(decision.active);
  decision = controller.evaluate(imu, start + 1'000'000'000LL);
  EXPECT_TRUE(decision.active);
  EXPECT_TRUE(decision.transitioned);
  EXPECT_EQ(decision.reason, EisBypassReason::kNone);

  ImuHealth dropped = healthy_imu();
  dropped.last_sample_age_ns = 250'000'000LL;
  decision = controller.evaluate(dropped, start + 1'033'000'000LL);
  EXPECT_FALSE(decision.active);
  EXPECT_TRUE(decision.transitioned);
  EXPECT_EQ(decision.reason, EisBypassReason::kImuDropped);

  decision = controller.evaluate(dropped, start + 1'200'000'000LL);
  EXPECT_EQ(decision.reason, EisBypassReason::kImuDropped);
  decision = controller.evaluate(imu, start + 1'200'000'000LL);
  EXPECT_EQ(decision.reason, EisBypassReason::kRecovering);
  decision = controller.evaluate(imu, start + 2'200'000'000LL);
  EXPECT_TRUE(decision.active);
  const auto status = controller.status();
  EXPECT_EQ(status.transitions_to_active, 2u);
  EXPECT_EQ(status.transitions_to_bypass, 1u);
  EXPECT_GT(status.last_transition_ns, 0);
}

TEST(EisController, DistinguishesImuFailureReasons)
{
  EisController controller(ready_config(0));
  ImuHealth no_device;
  EXPECT_EQ(
    controller.evaluate(no_device, 10).reason,
    EisBypassReason::kImuDeviceUnavailable);
  ImuHealth no_samples;
  no_samples.device_open = true;
  EXPECT_EQ(
    controller.evaluate(no_samples, 10).reason,
    EisBypassReason::kImuNoSamples);
  ImuHealth low_rate = healthy_imu(150.0);
  low_rate.healthy = false;
  EXPECT_EQ(
    controller.evaluate(low_rate, 10).reason,
    EisBypassReason::kImuRateLow);
}

TEST(EisController, GpuWarpFailureBypassesUntilRetryRecovers)
{
  EisController controller(ready_config(0));
  ASSERT_TRUE(controller.evaluate(healthy_imu(), 1'000'000'000LL).active);
  controller.set_gpu(false, EisBypassReason::kGpuWarpFailed, 1'000'000'000LL);
  auto decision = controller.evaluate(healthy_imu(), 1'000'033'000'000LL);
  EXPECT_FALSE(decision.active);
  EXPECT_EQ(decision.reason, EisBypassReason::kGpuWarpFailed);
  controller.set_gpu(true, EisBypassReason::kNone, 1'010'000'000LL);
  decision = controller.evaluate(healthy_imu(), 1'010'000'000LL);
  EXPECT_TRUE(decision.active);
}
}  // namespace
