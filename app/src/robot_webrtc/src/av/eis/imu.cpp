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
#include "robot_webrtc/av/eis/imu.hpp"

#include <algorithm>

namespace robot_webrtc::av
{
ImuBuffer::ImuBuffer(size_t capacity)
: capacity_(std::max<size_t>(1, capacity))
{
}

bool ImuBuffer::push(const ImuSample & sample)
{
  if (!samples_.empty() && sample.ts_mono_ns <= samples_.back().ts_mono_ns) {
    return false;
  }
  samples_.push_back(sample);
  while (samples_.size() > capacity_) {
    samples_.pop_front();
  }
  return true;
}

void ImuBuffer::clear()
{
  samples_.clear();
}

bool ImuBuffer::latest(ImuSample & out) const
{
  if (samples_.empty()) {
    return false;
  }
  out = samples_.back();
  return true;
}

int64_t ImuBuffer::last_ts_mono_ns() const
{
  return samples_.empty() ? 0 : samples_.back().ts_mono_ns;
}

ImuRateInfo ImuBuffer::rate_info(int64_t window_ns) const
{
  ImuRateInfo info;
  if (samples_.size() < 2) {
    return info;
  }
  const int64_t last_ts = samples_.back().ts_mono_ns;
  const int64_t cutoff = last_ts - std::max<int64_t>(1, window_ns);
  auto it = samples_.end();
  while (it != samples_.begin()) {
    auto previous = it;
    --previous;
    if (previous->ts_mono_ns < cutoff) {
      break;
    }
    it = previous;
  }
  info.samples = static_cast<size_t>(samples_.end() - it);
  if (info.samples < 2) {
    return info;
  }
  info.span_ns = last_ts - it->ts_mono_ns;
  if (info.span_ns > 0) {
    info.rate_hz = static_cast<double>(info.samples - 1) /
      (static_cast<double>(info.span_ns) / 1e9);
  }
  return info;
}

void ImuBuffer::samples_between(
  int64_t from_ns, int64_t to_ns, std::vector<ImuSample> & out) const
{
  out.clear();
  if (from_ns > to_ns) {
    return;
  }
  for (const auto & sample : samples_) {
    if (sample.ts_mono_ns > to_ns) {
      break;
    }
    if (sample.ts_mono_ns >= from_ns) {
      out.push_back(sample);
    }
  }
}

std::vector<ImuSample> ImuBuffer::snapshot() const
{
  return std::vector<ImuSample>(samples_.begin(), samples_.end());
}
}  // namespace robot_webrtc::av
