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
#include <deque>

namespace robot_webrtc::common
{
// Latency bookkeeping for acceptance criterion ⑤.  Samples are milliseconds;
// the percentile is computed over the most recent window so a long run does
// not hide a regression behind ancient history.
class LatencyStats
{
public:
  explicit LatencyStats(size_t window = 512);

  void add(double milliseconds);
  // 0.0 when no sample exists yet.
  double percentile(double fraction) const;
  double max() const;
  size_t count() const {return samples_.size();}
  void clear();

private:
  size_t window_;
  std::deque<double> samples_;
};
}  // namespace robot_webrtc::common
