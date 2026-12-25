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
#include "robot_webrtc/av/audio/audio_policy.hpp"

#include <cmath>
#include <cstdint>

namespace robot_webrtc::av
{
int volume_percent_to_raw(
  int percent, int raw_min, int raw_max, double db_step)
{
  if (percent <= 0) {
    return raw_min;
  }
  if (percent >= 100) {
    return raw_max;
  }
  if (!std::isfinite(db_step) || db_step <= 0.0 || raw_max <= raw_min) {
    return raw_min;
  }
  const double db = 20.0 * std::log10(static_cast<double>(percent) / 100.0);
  double raw = static_cast<double>(raw_max) + db / db_step;
  if (raw < raw_min) {
    raw = raw_min;
  }
  if (raw > raw_max) {
    raw = raw_max;
  }
  return static_cast<int>(std::lround(raw));
}
}  // namespace robot_webrtc::av
