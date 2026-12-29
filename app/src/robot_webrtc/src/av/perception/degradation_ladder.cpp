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
#include "robot_webrtc/av/perception/degradation_ladder.hpp"

#include <algorithm>
#include <cmath>

namespace robot_webrtc::av
{
namespace
{

uint32_t stride_for_fps(uint32_t input_fps, uint32_t fps)
{
  if (fps == 0 || input_fps == 0) {
    return 1;
  }
  const double value = static_cast<double>(input_fps) / static_cast<double>(fps);
  return static_cast<uint32_t>(std::max(1.0, std::round(value)));
}
}  // namespace

const char * degrade_level_name(PerceptionDegradeLevel level)
{
  switch (level) {
    case PerceptionDegradeLevel::kNormal: return "normal";
    case PerceptionDegradeLevel::kLowFps: return "low_fps";
    case PerceptionDegradeLevel::kDepthOff: return "depth_off";
    case PerceptionDegradeLevel::kStopped: return "stopped";
  }
  return "unknown";
}

bool validate_degradation_config(
  const DegradationConfig & config, std::string & error)
{
  if (config.input_fps < 1 || config.input_fps > 240) {
    error = "ladder.input_fps must be in [1, 240]";
    return false;
  }
  if (config.target_fps < 1 || config.target_fps > config.input_fps) {
    error = "ladder.target_fps must be in [1, input_fps]";
    return false;
  }
  if (config.min_fps < 1 || config.min_fps > config.target_fps) {
    error = "ladder.min_fps must be in [1, target_fps]";
    return false;
  }
  if (config.max_fps < config.target_fps || config.max_fps > config.input_fps) {
    error = "ladder.max_fps must be in [target_fps, input_fps]";
    return false;
  }
  if (!std::isfinite(config.high_watermark) || !std::isfinite(config.low_watermark) ||
    config.high_watermark <= 0.0 || config.high_watermark > 1.0 ||
    config.low_watermark < 0.0 || config.low_watermark >= config.high_watermark)
  {
    error = "ladder watermarks must satisfy 0 <= low < high <= 1";
    return false;
  }
  if (config.sustained_pressure_ns < 1'000'000 ||
    config.sustained_pressure_ns > 60'000'000'000LL)
  {
    error = "ladder.sustained_pressure_ns must be in [1 ms, 60 s]";
    return false;
  }
  if (config.recovery_stable_ns < 1'000'000 ||
    config.recovery_stable_ns > 60'000'000'000LL)
  {
    error = "ladder.recovery_stable_ns must be in [1 ms, 60 s]";
    return false;
  }
  return true;
}

DegradationLadder::DegradationLadder(const DegradationConfig & config)
: input_fps_(config.input_fps),
  base_stride_(stride_for_fps(config.input_fps, config.target_fps)),
  max_stride_(stride_for_fps(config.input_fps, config.min_fps)),
  high_watermark_(config.high_watermark),
  low_watermark_(config.low_watermark),
  sustained_pressure_ns_(config.sustained_pressure_ns),
  recovery_stable_ns_(config.recovery_stable_ns),
  stride_(base_stride_)
{
  if (max_stride_ < base_stride_) {
    max_stride_ = base_stride_;
  }
}

double DegradationLadder::current_fps() const
{
  return static_cast<double>(input_fps_) / static_cast<double>(std::max(1u, stride_));
}

bool DegradationLadder::observe(int64_t now_ns, bool overloaded, double utilisation)
{
  const bool pressured = overloaded || utilisation >= high_watermark_;
  if (pressured) {
    calm_active_ = false;
    if (!pressure_active_) {
      pressure_active_ = true;
      pressure_since_ns_ = now_ns;
      return false;
    }
    if (now_ns - pressure_since_ns_ < sustained_pressure_ns_) {
      return false;
    }
    pressure_since_ns_ = now_ns;
    return escalate();
  }

  pressure_active_ = false;
  if (utilisation > low_watermark_) {
    calm_active_ = false;
    return false;
  }
  if (!calm_active_) {
    calm_active_ = true;
    calm_since_ns_ = now_ns;
    return false;
  }
  if (now_ns - calm_since_ns_ < recovery_stable_ns_) {
    return false;
  }
  calm_since_ns_ = now_ns;
  return recover();
}

bool DegradationLadder::escalate_now()
{
  pressure_active_ = false;
  calm_active_ = false;
  return escalate();
}

void DegradationLadder::reset()
{
  level_ = PerceptionDegradeLevel::kNormal;
  stride_ = base_stride_;
  pressure_active_ = false;
  calm_active_ = false;
  pressure_since_ns_ = 0;
  calm_since_ns_ = 0;
}

bool DegradationLadder::escalate()
{
  if (level_ == PerceptionDegradeLevel::kNormal) {
    if (stride_ < max_stride_) {
      stride_++;
      return true;
    }
    level_ = PerceptionDegradeLevel::kLowFps;
    stride_ = max_stride_;
    return true;
  }
  if (level_ == PerceptionDegradeLevel::kLowFps) {
    level_ = PerceptionDegradeLevel::kDepthOff;
    stride_ = base_stride_;
    return true;
  }
  if (level_ == PerceptionDegradeLevel::kDepthOff) {
    level_ = PerceptionDegradeLevel::kStopped;
    return true;
  }
  return false;
}

bool DegradationLadder::recover()
{
  if (level_ == PerceptionDegradeLevel::kStopped) {
    level_ = PerceptionDegradeLevel::kDepthOff;
    stride_ = base_stride_;
    return true;
  }
  if (level_ == PerceptionDegradeLevel::kDepthOff) {
    level_ = PerceptionDegradeLevel::kLowFps;
    stride_ = max_stride_;
    return true;
  }
  if (level_ == PerceptionDegradeLevel::kLowFps) {
    level_ = PerceptionDegradeLevel::kNormal;
    stride_ = base_stride_;
    return true;
  }
  if (level_ == PerceptionDegradeLevel::kNormal && stride_ > base_stride_) {
    stride_--;
    return true;
  }
  return false;
}
}  // namespace robot_webrtc::av
