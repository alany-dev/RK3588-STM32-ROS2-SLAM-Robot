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
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL
// THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
// THE SOFTWARE.

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>

#include "robot_webrtc/control/protocol/motion_frame.hpp"

// The 36-byte little-endian layout of
// .scratch/robot-webrtc/issues/13-control-protocol.md §2.  The browser
// generates these bytes, so the offsets are checked literally here.
namespace
{
using robot_webrtc::control::AxisStatus;
using robot_webrtc::control::RawMotionFrame;
using robot_webrtc::control::check_normalized_axis;
using robot_webrtc::control::kMotionFlagDeadman;
using robot_webrtc::control::kMotionFlagEnable;
using robot_webrtc::control::kMotionFlagEstopRequest;
using robot_webrtc::control::kMotionFrameSize;
using robot_webrtc::control::parse_motion_frame;
using robot_webrtc::control::write_motion_frame;

RawMotionFrame sample()
{
  RawMotionFrame frame;
  frame.version = robot_webrtc::control::kMotionProtocolVersion;
  frame.type = robot_webrtc::control::kMotionFrameType;
  frame.flags = kMotionFlagDeadman | kMotionFlagEnable;
  frame.seq = 0x01020304;
  frame.control_token = 0x11223344;
  frame.sender_mono_ms = 0x55667788;
  frame.linear = 0.5F;
  frame.steering = -0.25F;
  frame.angular = 0.125F;
  frame.gimbal_pan = 0.75F;
  frame.gimbal_tilt = -1.0F;
  return frame;
}

TEST(MotionFrameTest, LayoutMatchesTheContract)
{
  uint8_t bytes[kMotionFrameSize] = {0};
  write_motion_frame(sample(), bytes);
  EXPECT_EQ(bytes[0], 1);
  EXPECT_EQ(bytes[1], 1);
  // flags at 2 (LE u16), seq at 4, token at 8, sender clock at 12.
  EXPECT_EQ(bytes[2], 0x03);
  EXPECT_EQ(bytes[3], 0x00);
  EXPECT_EQ(bytes[4], 0x04);
  EXPECT_EQ(bytes[5], 0x03);
  EXPECT_EQ(bytes[6], 0x02);
  EXPECT_EQ(bytes[7], 0x01);
  EXPECT_EQ(bytes[8], 0x44);
  EXPECT_EQ(bytes[12], 0x88);
  // f32 payload starts at 16: 0.5F is 0x3F000000 little-endian.
  EXPECT_EQ(bytes[16], 0x00);
  EXPECT_EQ(bytes[17], 0x00);
  EXPECT_EQ(bytes[18], 0x00);
  EXPECT_EQ(bytes[19], 0x3F);
}

TEST(MotionFrameTest, RoundTripsEveryField)
{
  uint8_t bytes[kMotionFrameSize] = {0};
  write_motion_frame(sample(), bytes);
  RawMotionFrame parsed;
  ASSERT_TRUE(parse_motion_frame(bytes, sizeof(bytes), parsed));
  EXPECT_EQ(parsed.flags, static_cast<uint16_t>(kMotionFlagDeadman | kMotionFlagEnable));
  EXPECT_TRUE(parsed.deadman());
  EXPECT_TRUE(parsed.enabled());
  EXPECT_FALSE(parsed.estop_request());
  EXPECT_EQ(parsed.seq, 0x01020304u);
  EXPECT_EQ(parsed.control_token, 0x11223344u);
  EXPECT_EQ(parsed.sender_mono_ms, 0x55667788u);
  EXPECT_FLOAT_EQ(parsed.linear, 0.5F);
  EXPECT_FLOAT_EQ(parsed.steering, -0.25F);
  EXPECT_FLOAT_EQ(parsed.angular, 0.125F);
  EXPECT_FLOAT_EQ(parsed.gimbal_pan, 0.75F);
  EXPECT_FLOAT_EQ(parsed.gimbal_tilt, -1.0F);
}

TEST(MotionFrameTest, WrongLengthVersionOrTypeIsRejected)
{
  RawMotionFrame frame = sample();
  uint8_t bytes[kMotionFrameSize] = {0};
  write_motion_frame(frame, bytes);
  RawMotionFrame parsed;
  EXPECT_FALSE(parse_motion_frame(bytes, kMotionFrameSize - 1, parsed));
  EXPECT_FALSE(parse_motion_frame(bytes, kMotionFrameSize + 1, parsed));
  EXPECT_FALSE(parse_motion_frame(nullptr, kMotionFrameSize, parsed));
  bytes[0] = 2;
  EXPECT_FALSE(parse_motion_frame(bytes, kMotionFrameSize, parsed));
  bytes[0] = 1;
  bytes[1] = 9;
  EXPECT_FALSE(parse_motion_frame(bytes, kMotionFrameSize, parsed));
}

TEST(MotionFrameTest, EstopFlagIsDecodedIndependentlyOfMotionFlags)
{
  RawMotionFrame frame = sample();
  frame.flags = kMotionFlagEstopRequest;
  uint8_t bytes[kMotionFrameSize] = {0};
  write_motion_frame(frame, bytes);
  RawMotionFrame parsed;
  ASSERT_TRUE(parse_motion_frame(bytes, sizeof(bytes), parsed));
  EXPECT_TRUE(parsed.estop_request());
  EXPECT_FALSE(parsed.deadman());
  EXPECT_FALSE(parsed.enabled());
}

TEST(MotionFrameTest, NonFiniteAxesAreRejectedWithoutTouchingTheOutput)
{
  RawMotionFrame frame = sample();
  frame.linear = std::numeric_limits<float>::quiet_NaN();
  uint8_t bytes[kMotionFrameSize] = {0};
  write_motion_frame(frame, bytes);
  RawMotionFrame parsed;
  parsed.seq = 42;
  EXPECT_FALSE(parse_motion_frame(bytes, sizeof(bytes), parsed));
  // A rejected frame must not leak half-decoded state into the arbiter.
  EXPECT_EQ(parsed.seq, 42u);
  frame = sample();
  frame.steering = std::numeric_limits<float>::infinity();
  write_motion_frame(frame, bytes);
  EXPECT_FALSE(parse_motion_frame(bytes, sizeof(bytes), parsed));
  frame = sample();
  frame.gimbal_tilt = -std::numeric_limits<float>::infinity();
  write_motion_frame(frame, bytes);
  EXPECT_FALSE(parse_motion_frame(bytes, sizeof(bytes), parsed));
}

TEST(MotionFrameTest, AxisGuardRejectsOutOfRangeInsteadOfClamping)
{
  EXPECT_EQ(check_normalized_axis(0.0F), AxisStatus::kOk);
  EXPECT_EQ(check_normalized_axis(-1.0F), AxisStatus::kOk);
  EXPECT_EQ(check_normalized_axis(1.0F), AxisStatus::kOk);
  EXPECT_EQ(check_normalized_axis(1.01F), AxisStatus::kOutOfRange);
  EXPECT_EQ(check_normalized_axis(-1.01F), AxisStatus::kOutOfRange);
  EXPECT_EQ(check_normalized_axis(std::numeric_limits<float>::quiet_NaN()), AxisStatus::kNotFinite);
}

}  // namespace
