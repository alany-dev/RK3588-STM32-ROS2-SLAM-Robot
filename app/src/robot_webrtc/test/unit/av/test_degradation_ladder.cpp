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

#include <string>

#include "robot_webrtc/av/perception/degradation_ladder.hpp"

namespace
{
using robot_webrtc::av::DegradationConfig;
using robot_webrtc::av::DegradationLadder;
using robot_webrtc::av::PerceptionDegradeLevel;
using robot_webrtc::av::validate_degradation_config;

DegradationConfig fastConfig()
{
  DegradationConfig config;
  config.input_fps = 30;
  config.target_fps = 10;
  config.min_fps = 5;
  config.max_fps = 15;
  config.sustained_pressure_ns = 3'000'000'000;
  config.recovery_stable_ns = 2'000'000'000;
  return config;
}

TEST(DegradationLadder, DefaultsAreTenHzWithFiveHzFloor)
{
  DegradationLadder ladder(fastConfig());
  EXPECT_EQ(ladder.level(), PerceptionDegradeLevel::kNormal);
  EXPECT_EQ(ladder.stride(), 3u);
  EXPECT_EQ(ladder.base_stride(), 3u);
  EXPECT_EQ(ladder.max_stride(), 6u);
  EXPECT_DOUBLE_EQ(ladder.current_fps(), 10.0);
  EXPECT_TRUE(ladder.depth_allowed());
  EXPECT_TRUE(ladder.ai_allowed());
}

TEST(DegradationLadder, ValidationRejectsIllegalRanges)
{
  std::string error;
  DegradationConfig config = fastConfig();
  EXPECT_TRUE(validate_degradation_config(config, error));
  config.target_fps = 4;
  EXPECT_FALSE(validate_degradation_config(config, error));
  config = fastConfig();
  config.min_fps = 11;
  EXPECT_FALSE(validate_degradation_config(config, error));
  config = fastConfig();
  config.high_watermark = 0.3;
  config.low_watermark = 0.4;
  EXPECT_FALSE(validate_degradation_config(config, error));
  config = fastConfig();
  config.sustained_pressure_ns = 0;
  EXPECT_FALSE(validate_degradation_config(config, error));
}

TEST(DegradationLadder, EscalatesTenHzToFiveHzDepthOffThenStopped)
{
  DegradationConfig config = fastConfig();
  config.sustained_pressure_ns = 100'000'000;
  config.recovery_stable_ns = 100'000'000;
  DegradationLadder ladder(config);
  // First pressure sample only starts the timer.
  EXPECT_FALSE(ladder.observe(0, false, 0.9));
  EXPECT_EQ(ladder.stride(), 3u);
  // Sustained pressure raises the stride one step per window until 5 Hz.
  EXPECT_TRUE(ladder.observe(100'000'000, false, 0.9));
  EXPECT_EQ(ladder.level(), PerceptionDegradeLevel::kNormal);
  EXPECT_EQ(ladder.stride(), 4u);
  EXPECT_TRUE(ladder.observe(200'000'000, false, 0.9));
  EXPECT_EQ(ladder.stride(), 5u);
  EXPECT_TRUE(ladder.observe(300'000'000, false, 0.9));
  EXPECT_EQ(ladder.stride(), 6u);
  EXPECT_TRUE(ladder.observe(400'000'000, false, 0.9));
  EXPECT_EQ(ladder.level(), PerceptionDegradeLevel::kLowFps);
  EXPECT_EQ(ladder.stride(), 6u);
  EXPECT_EQ(ladder.current_fps() <= 5.01, true);
  EXPECT_TRUE(ladder.observe(500'000'000, false, 0.9));
  EXPECT_EQ(ladder.level(), PerceptionDegradeLevel::kDepthOff);
  EXPECT_FALSE(ladder.depth_allowed());
  EXPECT_TRUE(ladder.ai_allowed());
  EXPECT_EQ(ladder.stride(), 3u);
  EXPECT_TRUE(ladder.observe(600'000'000, false, 0.9));
  EXPECT_EQ(ladder.level(), PerceptionDegradeLevel::kStopped);
  EXPECT_FALSE(ladder.ai_allowed());
  EXPECT_FALSE(ladder.observe(900'000'000, false, 0.9));
}

TEST(DegradationLadder, HardCapDropCountsAsPressureEvenWhenUtilisationIsLow)
{
  DegradationConfig config = fastConfig();
  config.sustained_pressure_ns = 50'000'000;
  config.recovery_stable_ns = 50'000'000;
  DegradationLadder ladder(config);
  EXPECT_FALSE(ladder.observe(0, true, 0.1));
  EXPECT_TRUE(ladder.observe(50'000'000, true, 0.1));
  EXPECT_EQ(ladder.stride(), 4u);
  // A calm sample resets the pressure window.
  EXPECT_FALSE(ladder.observe(100'000'000, false, 0.1));
  EXPECT_FALSE(ladder.observe(200'000'000, true, 0.1));
  EXPECT_FALSE(ladder.observe(249'000'000, true, 0.1));
  EXPECT_TRUE(ladder.observe(250'000'000, true, 0.1));
  EXPECT_EQ(ladder.stride(), 5u);
}

TEST(DegradationLadder, RecoversOneStepPerStableCalmWindow)
{
  DegradationConfig config = fastConfig();
  config.sustained_pressure_ns = 100'000'000;
  config.recovery_stable_ns = 100'000'000;
  DegradationLadder ladder(config);
  int64_t now = 0;
  EXPECT_FALSE(ladder.observe(now, false, 0.9));
  for (int i = 0; i < 6; ++i) {
    now += 100'000'000;
    ladder.observe(now, false, 0.9);
  }
  ASSERT_EQ(ladder.level(), PerceptionDegradeLevel::kStopped);
  // A non-calm sample resets the recovery timer.
  now += 100'000'000;
  EXPECT_FALSE(ladder.observe(now, false, 0.1));
  now += 100'000'000;
  EXPECT_FALSE(ladder.observe(now, false, 0.6));
  now += 100'000'000;
  EXPECT_FALSE(ladder.observe(now, false, 0.1));
  now += 100'000'000;
  EXPECT_TRUE(ladder.observe(now, false, 0.1));
  EXPECT_EQ(ladder.level(), PerceptionDegradeLevel::kDepthOff);
  now += 100'000'000;
  EXPECT_TRUE(ladder.observe(now, false, 0.1));
  EXPECT_EQ(ladder.level(), PerceptionDegradeLevel::kLowFps);
  now += 100'000'000;
  EXPECT_TRUE(ladder.observe(now, false, 0.1));
  EXPECT_EQ(ladder.level(), PerceptionDegradeLevel::kNormal);
  EXPECT_EQ(ladder.stride(), 3u);
}

TEST(DegradationLadder, NormalRecoveryWalksStrideBackToBase)
{
  DegradationConfig config = fastConfig();
  config.sustained_pressure_ns = 100'000'000;
  config.recovery_stable_ns = 100'000'000;
  DegradationLadder ladder(config);
  EXPECT_FALSE(ladder.observe(0, false, 0.9));
  EXPECT_TRUE(ladder.observe(100'000'000, false, 0.9));
  EXPECT_TRUE(ladder.observe(200'000'000, false, 0.9));
  ASSERT_EQ(ladder.stride(), 5u);
  EXPECT_FALSE(ladder.observe(300'000'000, false, 0.1));
  EXPECT_TRUE(ladder.observe(400'000'000, false, 0.1));
  EXPECT_EQ(ladder.stride(), 4u);
  EXPECT_TRUE(ladder.observe(500'000'000, false, 0.1));
  EXPECT_EQ(ladder.stride(), 3u);
  EXPECT_FALSE(ladder.observe(600'000'000, false, 0.1));
  EXPECT_EQ(ladder.stride(), 3u);
}
}  // namespace
