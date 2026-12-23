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
#include "robot_webrtc/common/metrics/latency_stats.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

namespace robot_webrtc::common
{
LatencyStats::LatencyStats(size_t window)
: window_(window == 0 ? 1 : window)
{
}

void LatencyStats::add(double milliseconds)
{
  samples_.push_back(milliseconds);
  while (samples_.size() > window_) {
    samples_.pop_front();
  }
}

double LatencyStats::percentile(double fraction) const
{
  if (samples_.empty()) {
    return 0.0;
  }
  std::vector<double> sorted(samples_.begin(), samples_.end());
  std::sort(sorted.begin(), sorted.end());
  const double clamped = std::clamp(fraction, 0.0, 1.0);
  size_t index = static_cast<size_t>(std::ceil(clamped * static_cast<double>(sorted.size())));
  if (index == 0) {
    index = 1;
  }
  if (index > sorted.size()) {
    index = sorted.size();
  }
  return sorted[index - 1];
}

double LatencyStats::max() const
{
  if (samples_.empty()) {
    return 0.0;
  }
  return *std::max_element(samples_.begin(), samples_.end());
}

void LatencyStats::clear()
{
  samples_.clear();
}
}  // namespace robot_webrtc::common
