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

#include "robot_webrtc/control/protocol/motion_frame.hpp"

#include <cmath>
#include <cstring>

namespace robot_webrtc::control
{
namespace
{
uint16_t load_u16(const uint8_t * p)
{
  return static_cast<uint16_t>(p[0] | (static_cast<uint16_t>(p[1]) << 8));
}

uint32_t load_u32(const uint8_t * p)
{
  return static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8) |
         (static_cast<uint32_t>(p[2]) << 16) | (static_cast<uint32_t>(p[3]) << 24);
}

float load_f32(const uint8_t * p)
{
  const uint32_t bits = load_u32(p);
  float value = 0.0F;
  std::memcpy(&value, &bits, sizeof(value));
  return value;
}

void store_u16(uint8_t * p, uint16_t value)
{
  p[0] = static_cast<uint8_t>(value & 0xFFU);
  p[1] = static_cast<uint8_t>((value >> 8) & 0xFFU);
}

void store_u32(uint8_t * p, uint32_t value)
{
  p[0] = static_cast<uint8_t>(value & 0xFFU);
  p[1] = static_cast<uint8_t>((value >> 8) & 0xFFU);
  p[2] = static_cast<uint8_t>((value >> 16) & 0xFFU);
  p[3] = static_cast<uint8_t>((value >> 24) & 0xFFU);
}

void store_f32(uint8_t * p, float value)
{
  uint32_t bits = 0;
  std::memcpy(&bits, &value, sizeof(bits));
  store_u32(p, bits);
}
}  // namespace

bool parse_motion_frame(const uint8_t * data, size_t size, RawMotionFrame & out)
{
  if (data == nullptr || size != kMotionFrameSize) {
    return false;
  }
  RawMotionFrame frame;
  frame.version = data[0];
  frame.type = data[1];
  if (frame.version != kMotionProtocolVersion || frame.type != kMotionFrameType) {
    return false;
  }
  frame.flags = load_u16(data + 2);
  frame.seq = load_u32(data + 4);
  frame.control_token = load_u32(data + 8);
  frame.sender_mono_ms = load_u32(data + 12);
  frame.linear = load_f32(data + 16);
  frame.steering = load_f32(data + 20);
  frame.angular = load_f32(data + 24);
  frame.gimbal_pan = load_f32(data + 28);
  frame.gimbal_tilt = load_f32(data + 32);
  // A NaN/inf axis from a browser bug is a rejected frame, never a clamp:
  // the arbiter must not see a partially decoded command.
  if (!std::isfinite(frame.linear) || !std::isfinite(frame.steering) ||
    !std::isfinite(frame.angular) || !std::isfinite(frame.gimbal_pan) ||
    !std::isfinite(frame.gimbal_tilt))
  {
    return false;
  }
  out = frame;
  return true;
}

void write_motion_frame(const RawMotionFrame & frame, uint8_t out[kMotionFrameSize])
{
  out[0] = frame.version;
  out[1] = frame.type;
  store_u16(out + 2, frame.flags);
  store_u32(out + 4, frame.seq);
  store_u32(out + 8, frame.control_token);
  store_u32(out + 12, frame.sender_mono_ms);
  store_f32(out + 16, frame.linear);
  store_f32(out + 20, frame.steering);
  store_f32(out + 24, frame.angular);
  store_f32(out + 28, frame.gimbal_pan);
  store_f32(out + 32, frame.gimbal_tilt);
}

AxisStatus check_normalized_axis(float value)
{
  if (!std::isfinite(value)) {
    return AxisStatus::kNotFinite;
  }
  if (value < -1.0F || value > 1.0F) {
    return AxisStatus::kOutOfRange;
  }
  return AxisStatus::kOk;
}
}  // namespace robot_webrtc::control
