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

#include <cstddef>
#include <cstdint>
#include <functional>

namespace robot_webrtc::common
{
using NowFn = std::function<int64_t()>;

struct ClockFns
{
  NowFn realtime_ns;
  NowFn monotonic_ns;
};

int64_t realtime_now_ns();
int64_t monotonic_now_ns();
ClockFns default_clock_fns();

// Estimates the monotonic-to-realtime offset (realtime - monotonic) as the
// median of a small sample set.  Refreshed periodically by the capture
// pipeline, matching the legacy camera node's 31-sample median.
class ClockOffsetEstimator
{
public:
  ClockOffsetEstimator(NowFn realtime_now, NowFn monotonic_now, size_t samples = 31);

  int64_t refresh();
  int64_t offset_ns() const;

private:
  NowFn realtime_now_;
  NowFn monotonic_now_;
  size_t samples_ = 31;
  int64_t offset_ns_ = 0;
};
}  // namespace robot_webrtc::common
