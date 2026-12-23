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
#include "robot_webrtc/common/time/clock.hpp"

#include <time.h>

#include <algorithm>
#include <vector>

namespace robot_webrtc::common
{
int64_t realtime_now_ns()
{
  timespec ts;
  clock_gettime(CLOCK_REALTIME, &ts);
  return static_cast<int64_t>(ts.tv_sec) * 1'000'000'000LL + ts.tv_nsec;
}

int64_t monotonic_now_ns()
{
  timespec ts;
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return static_cast<int64_t>(ts.tv_sec) * 1'000'000'000LL + ts.tv_nsec;
}

ClockFns default_clock_fns()
{
  return ClockFns{&realtime_now_ns, &monotonic_now_ns};
}

ClockOffsetEstimator::ClockOffsetEstimator(
  NowFn realtime_now, NowFn monotonic_now, size_t samples)
: realtime_now_(std::move(realtime_now)),
  monotonic_now_(std::move(monotonic_now)),
  samples_(samples == 0 ? 1 : samples)
{
}

int64_t ClockOffsetEstimator::refresh()
{
  std::vector<int64_t> offsets;
  offsets.reserve(samples_);
  for (size_t i = 0; i < samples_; ++i) {
    const int64_t mono = monotonic_now_();
    const int64_t real = realtime_now_();
    offsets.push_back(real - mono);
  }
  std::sort(offsets.begin(), offsets.end());
  offset_ns_ = offsets[offsets.size() / 2];
  return offset_ns_;
}

int64_t ClockOffsetEstimator::offset_ns() const
{
  return offset_ns_;
}
}  // namespace robot_webrtc::common
