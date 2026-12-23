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

#pragma once

#include <cstddef>
#include <cstdint>

namespace robot_webrtc::control
{
// Normalized 20 Hz motion setpoint carried on the unreliable `motion`
// DataChannel.  Wire format is the fixed 36-byte little-endian frame defined
// by `.scratch/robot-webrtc/issues/13-control-protocol.md` §2.
constexpr uint8_t kMotionProtocolVersion = 1;
constexpr uint8_t kMotionFrameType = 1;
constexpr size_t kMotionFrameSize = 36;

constexpr uint16_t kMotionFlagDeadman = 1U << 0;
constexpr uint16_t kMotionFlagEnable = 1U << 1;
constexpr uint16_t kMotionFlagEstopRequest = 1U << 2;

struct RawMotionFrame
{
  uint8_t version = 0;
  uint8_t type = 0;
  uint16_t flags = 0;
  uint32_t seq = 0;
  uint32_t control_token = 0;
  uint32_t sender_mono_ms = 0;
  float linear = 0.0F;
  float steering = 0.0F;
  float angular = 0.0F;
  float gimbal_pan = 0.0F;
  float gimbal_tilt = 0.0F;

  bool deadman() const {return (flags & kMotionFlagDeadman) != 0;}
  bool enabled() const {return (flags & kMotionFlagEnable) != 0;}
  bool estop_request() const {return (flags & kMotionFlagEstopRequest) != 0;}
};

// Parses and validates the fixed frame header and payload.  Unknown versions
// or types, wrong lengths and non-finite values are rejected without touching
// the caller's output.
bool parse_motion_frame(const uint8_t * data, size_t size, RawMotionFrame & out);

// Serializes a frame; returns exactly kMotionFrameSize bytes.
void write_motion_frame(const RawMotionFrame & frame, uint8_t out[kMotionFrameSize]);

// Dangerous override input (virtual joystick) is rejected instead of being
// silently clamped: a browser bug must not turn into a full-throttle command.
enum class AxisStatus
{
  kOk,
  kOutOfRange,
  kNotFinite,
};

AxisStatus check_normalized_axis(float value);
}  // namespace robot_webrtc::control
