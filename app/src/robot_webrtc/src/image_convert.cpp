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
#include "robot_webrtc/image_convert.hpp"

#include <algorithm>
#include <cstring>

namespace robot_webrtc
{
FramePacer::FramePacer(int64_t period_ns, int64_t tolerance_ns)
: period_ns_(period_ns), tolerance_ns_(tolerance_ns)
{
}

bool FramePacer::accept(int64_t now_ns)
{
  if (!has_accept_) {
    has_accept_ = true;
    last_accept_ns_ = now_ns;
    return true;
  }
  if (now_ns - last_accept_ns_ >= period_ns_ - tolerance_ns_) {
    last_accept_ns_ = now_ns;
    return true;
  }
  return false;
}

void FramePacer::reset()
{
  last_accept_ns_ = 0;
  has_accept_ = false;
}

int64_t FramePacer::period_ns() const
{
  return period_ns_;
}

int64_t FramePacer::last_accept_ns() const
{
  return has_accept_ ? last_accept_ns_ : 0;
}

namespace
{
inline uint8_t clamp_u8(int value)
{
  return static_cast<uint8_t>(std::clamp(value, 0, 255));
}

inline int yuv_to_r(int y, int v)
{
  // Full-range BT.601: R = Y + 1.402 * (V - 128)
  return y + ((1436 * (v - 128)) >> 10);
}

inline int yuv_to_g(int y, int u, int v)
{
  // G = Y - 0.344136 * (U - 128) - 0.714136 * (V - 128)
  return y - ((352 * (u - 128) + 731 * (v - 128)) >> 10);
}

inline int yuv_to_b(int y, int u)
{
  // B = Y + 1.772 * (U - 128)
  return y + ((1814 * (u - 128)) >> 10);
}
}  // namespace

bool nv12_to_rgb8(
  const uint8_t * nv12, uint32_t width, uint32_t height, uint32_t stride,
  uint32_t uv_offset, size_t buffer_bytes, uint8_t * rgb, size_t rgb_bytes)
{
  if (!nv12 || !rgb || width == 0 || height == 0) {
    return false;
  }
  if (stride < width || (width % 2) != 0) {
    return false;
  }
  const size_t row_bytes = static_cast<size_t>(stride) * height;
  const size_t uv_rows = (height + 1) / 2;
  const size_t uv_bytes = static_cast<size_t>(stride) * uv_rows;
  if (uv_offset < row_bytes) {
    return false;
  }
  if (uv_offset + uv_bytes > buffer_bytes) {
    return false;
  }
  if (rgb_bytes < static_cast<size_t>(width) * height * 3) {
    return false;
  }
  const uint8_t * uv = nv12 + uv_offset;
  for (uint32_t y = 0; y < height; ++y) {
    const uint8_t * y_row = nv12 + static_cast<size_t>(y) * stride;
    const uint8_t * uv_row = uv + static_cast<size_t>(y / 2) * stride;
    uint8_t * out = rgb + static_cast<size_t>(y) * width * 3;
    for (uint32_t x = 0; x < width; x += 2) {
      const int u = uv_row[x];
      const int v = uv_row[x + 1];
      const int y0 = y_row[x];
      const int y1 = y_row[x + 1];
      out[x * 3 + 0] = clamp_u8(yuv_to_r(y0, v));
      out[x * 3 + 1] = clamp_u8(yuv_to_g(y0, u, v));
      out[x * 3 + 2] = clamp_u8(yuv_to_b(y0, u));
      out[x * 3 + 3] = clamp_u8(yuv_to_r(y1, v));
      out[x * 3 + 4] = clamp_u8(yuv_to_g(y1, u, v));
      out[x * 3 + 5] = clamp_u8(yuv_to_b(y1, u));
    }
  }
  return true;
}
}  // namespace robot_webrtc
