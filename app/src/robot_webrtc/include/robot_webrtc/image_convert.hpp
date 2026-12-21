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

namespace robot_webrtc
{
// Rate limiter for the on-demand debug tap.  The capture path never waits on
// it: frames that arrive inside the min interval are dropped and counted.
class FramePacer
{
public:
  explicit FramePacer(int64_t period_ns, int64_t tolerance_ns = 2'000'000);

  // True when a frame at now_ns should be accepted.  The first call accepts.
  bool accept(int64_t now_ns);
  void reset();
  int64_t period_ns() const;
  int64_t last_accept_ns() const;

private:
  int64_t period_ns_ = 0;
  int64_t tolerance_ns_ = 0;
  int64_t last_accept_ns_ = 0;
  bool has_accept_ = false;
};

// NV12 (full-range BT.601, matching the ISP and legacy camera path) to packed
// RGB888 for the local debug image tap.  Returns false on invalid input.
bool nv12_to_rgb8(
  const uint8_t * nv12, uint32_t width, uint32_t height, uint32_t stride,
  uint32_t uv_offset, size_t buffer_bytes, uint8_t * rgb, size_t rgb_bytes);
}  // namespace robot_webrtc
