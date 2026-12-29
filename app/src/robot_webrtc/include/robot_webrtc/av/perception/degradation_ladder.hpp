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

namespace robot_webrtc::av
{
// Scheduling and degradation-ladder parameters for the perception stage.
// The ladder walks down 10 Hz -> 5 Hz -> depth off -> AI stopped whenever
// pressure persists, and walks back one step at a time only after a stable
// calm window.
struct DegradationConfig
{
  uint32_t input_fps = 30;
  uint32_t target_fps = 10;
  uint32_t min_fps = 5;
  // Upper bound accepted for target_fps (5-15 fps is the allowed operating
  // range); the ladder never speeds up past target_fps on its own.
  uint32_t max_fps = 15;
  double high_watermark = 0.75;
  double low_watermark = 0.40;
  int64_t sustained_pressure_ns = 3'000'000'000;
  int64_t recovery_stable_ns = 2'000'000'000;
};

enum class PerceptionDegradeLevel : uint32_t
{
  kNormal = 0,
  kLowFps = 1,
  kDepthOff = 2,
  kStopped = 3,
};

const char * degrade_level_name(PerceptionDegradeLevel level);

bool validate_degradation_config(
  const DegradationConfig & config, std::string & error);

// Pure state machine; all time arguments are caller-supplied monotonic ns so
// the hysteresis is deterministic in tests.
class DegradationLadder
{
public:
  explicit DegradationLadder(const DegradationConfig & config);

  // Feed one pressure sample.  `overloaded` is true when a hard-cap drop
  // (ring or in-flight window full) happened since the previous call;
  // `utilisation` is the current in-flight/ring occupancy in [0, 1].
  // Returns true when the ladder changed level or stride.
  bool observe(int64_t now_ns, bool overloaded, double utilisation);
  // Force one ladder step down (used after consecutive RKNN failures or a
  // 2 s inference timeout).  Returns true when the level/stride changed.
  bool escalate_now();
  // Reset to the configured normal operating level (manual retry primary).
  void reset();

  PerceptionDegradeLevel level() const {return level_;}
  uint32_t stride() const {return stride_;}
  uint32_t base_stride() const {return base_stride_;}
  uint32_t max_stride() const {return max_stride_;}
  double current_fps() const;
  bool depth_allowed() const
  {
    return level_ < PerceptionDegradeLevel::kDepthOff;
  }
  bool ai_allowed() const
  {
    return level_ < PerceptionDegradeLevel::kStopped;
  }

private:
  bool escalate();
  bool recover();

  uint32_t input_fps_ = 30;
  uint32_t base_stride_ = 3;
  uint32_t max_stride_ = 6;
  double high_watermark_ = 0.75;
  double low_watermark_ = 0.40;
  int64_t sustained_pressure_ns_ = 3'000'000'000;
  int64_t recovery_stable_ns_ = 2'000'000'000;
  PerceptionDegradeLevel level_ = PerceptionDegradeLevel::kNormal;
  uint32_t stride_ = 3;
  bool pressure_active_ = false;
  int64_t pressure_since_ns_ = 0;
  bool calm_active_ = false;
  int64_t calm_since_ns_ = 0;
};

}  // namespace robot_webrtc::av
