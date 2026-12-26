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
#include "robot_webrtc/av/perception/depth_decode.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace robot_webrtc::av
{
namespace
{
float half_to_float(uint16_t h)
{
  const uint32_t sign = static_cast<uint32_t>(h & 0x8000u) << 16;
  uint32_t exp = (h >> 10) & 0x1fu;
  uint32_t mant = h & 0x3ffu;
  uint32_t f = 0;
  if (exp == 0) {
    if (mant == 0) {
      f = sign;
    } else {
      exp = 127 - 15 + 1;
      while (!(mant & 0x400u)) {
        mant <<= 1;
        exp--;
      }
      mant &= 0x3ffu;
      f = sign | (exp << 23) | (mant << 13);
    }
  } else if (exp == 31) {
    f = sign | 0x7f800000u | (mant << 13);
  } else {
    f = sign | ((exp + 127 - 15) << 23) | (mant << 13);
  }
  float out = 0.0f;
  std::memcpy(&out, &f, sizeof(out));
  return out;
}

bool valid_depth(float v)
{
  return std::isfinite(v) && v > 0.001f && v < 100.0f;
}

// Bilinear sample with invalid-aware fallback: if any of the four neighbours
// is invalid, use the nearest valid neighbour (or 0 when none is valid).
float bilinear_valid_depth(
  const std::vector<float> & src, int sw, int sh, double u, double v)
{
  if (sw <= 0 || sh <= 0) {
    return 0.0f;
  }
  u = std::max(0.0, std::min(static_cast<double>(sw - 1), u));
  v = std::max(0.0, std::min(static_cast<double>(sh - 1), v));
  const int x0 = static_cast<int>(std::floor(u));
  const int y0 = static_cast<int>(std::floor(v));
  const int x1 = std::min(sw - 1, x0 + 1);
  const int y1 = std::min(sh - 1, y0 + 1);
  const double fx = u - x0;
  const double fy = v - y0;
  const float q00 = src[static_cast<size_t>(y0) * sw + x0];
  const float q01 = src[static_cast<size_t>(y0) * sw + x1];
  const float q10 = src[static_cast<size_t>(y1) * sw + x0];
  const float q11 = src[static_cast<size_t>(y1) * sw + x1];
  if (valid_depth(q00) && valid_depth(q01) && valid_depth(q10) && valid_depth(q11)) {
    const float top = static_cast<float>(q00 * (1.0 - fx) + q01 * fx);
    const float bot = static_cast<float>(q10 * (1.0 - fx) + q11 * fx);
    return static_cast<float>(top * (1.0 - fy) + bot * fy);
  }
  // Nearest valid neighbour.
  const int nx = fx < 0.5 ? x0 : x1;
  const int ny = fy < 0.5 ? y0 : y1;
  const float near = src[static_cast<size_t>(ny) * sw + nx];
  if (valid_depth(near)) {
    return near;
  }
  const float nearest = valid_depth(q00) ? q00 :
    (valid_depth(q01) ? q01 : (valid_depth(q10) ? q10 : (valid_depth(q11) ? q11 : 0.0f)));
  return nearest;
}
}  // namespace

bool decode_depth_output(
  const RawModelOutput & output, uint32_t expected_width, uint32_t expected_height,
  DecodedDepth & out)
{
  out = DecodedDepth{};
  if (!output.ok || output.tensors.empty()) {
    out.error = output.error.empty() ? "depth output missing" : output.error;
    return false;
  }
  const RawTensor & tensor = output.tensors[0];
  int width = 0;
  int height = 0;
  if (tensor.dims.size() == 4) {
    if (tensor.dims[1] > 1 && tensor.dims[2] > 1) {
      height = tensor.dims[1];
      width = tensor.dims[2];
      if (tensor.dims[3] != 1) {
        out.error = "unsupported depth NHWC channels";
        return false;
      }
    } else if (tensor.dims[2] > 1 && tensor.dims[3] > 1) {
      height = tensor.dims[2];
      width = tensor.dims[3];
      if (tensor.dims[1] != 1) {
        out.error = "unsupported depth NCHW channels";
        return false;
      }
    }
  } else if (tensor.dims.size() == 3) {
    height = tensor.dims[1];
    width = tensor.dims[2];
  } else if (tensor.dims.size() == 2) {
    height = tensor.dims[0];
    width = tensor.dims[1];
  }
  if (width <= 0 || height <= 0) {
    out.error = "dims mismatch: unsupported depth output dims";
    return false;
  }
  if (expected_width != 0 && expected_height != 0 &&
    (static_cast<uint32_t>(width) != expected_width ||
    static_cast<uint32_t>(height) != expected_height))
  {
    // Geometry can be configured; only reject when the output element count
    // does not match the configured input geometry.
    out.error = "depth output geometry does not match configured input";
    return false;
  }
  const size_t elements = static_cast<size_t>(width) * height;
  const size_t elem_bytes = tensor_dtype_bytes(tensor.dtype);
  if (elem_bytes == 0) {
    out.error = "unsupported depth dtype";
    return false;
  }
  // The selected models expose compact native NHWC [1,H,W,1].  A non-zero
  // stride is accepted only when it matches the logical width/height.
  if ((tensor.w_stride != 0 && static_cast<int>(tensor.w_stride) != width) ||
    (tensor.h_stride != 0 && static_cast<int>(tensor.h_stride) != height))
  {
    out.error = "unsupported padded depth output stride";
    return false;
  }
  if (tensor.bytes.size() < elements * elem_bytes) {
    out.error = "depth output bytes truncated";
    return false;
  }
  if ((tensor.dtype == TensorDtype::kInt8 || tensor.dtype == TensorDtype::kUint8) &&
    !(tensor.scale > 0.0f) && tensor.zero_point != 0)
  {
    out.error = "depth dequantization parameters invalid";
    return false;
  }
  out.width = width;
  out.height = height;
  out.depth.resize(elements);
  size_t valid = 0;
  for (size_t i = 0; i < elements; ++i) {
    float v = 0.0f;
    switch (tensor.dtype) {
      case TensorDtype::kFloat16: {
          uint16_t raw = 0;
          std::memcpy(&raw, tensor.bytes.data() + i * 2, 2);
          v = half_to_float(raw);
          break;
        }
      case TensorDtype::kFloat32: {
          float raw = 0.0f;
          std::memcpy(&raw, tensor.bytes.data() + i * 4, 4);
          v = raw;
          break;
        }
      case TensorDtype::kInt8: {
          const int8_t q = static_cast<int8_t>(tensor.bytes[i]);
          v = (static_cast<float>(q) - static_cast<float>(tensor.zero_point)) *
            tensor.scale;
          break;
        }
      case TensorDtype::kUint8: {
          const uint8_t q = tensor.bytes[i];
          v = (static_cast<float>(q) - static_cast<float>(tensor.zero_point)) *
            tensor.scale;
          break;
        }
    }
    if (valid_depth(v)) {
      out.depth[i] = v;
      valid++;
    } else {
      out.depth[i] = 0.0f;
    }
  }
  out.validity.total_pixels = static_cast<uint32_t>(elements);
  out.validity.valid_pixels = static_cast<uint32_t>(valid);
  out.validity.valid_ratio = elements > 0 ?
    static_cast<double>(valid) / static_cast<double>(elements) : 0.0;
  out.validity.valid = valid > 0;
  out.ok = true;
  return true;
}

void downsample_depth_to_grid(
  const DecodedDepth & decoded, uint32_t image_width, uint32_t image_height,
  int grid_width, int grid_height, std::vector<float> & depth, DepthValidity * validity)
{
  depth.assign(
    static_cast<size_t>(std::max(0, grid_width)) *
    std::max(0, grid_height), 0.0f);
  if (!decoded.ok || decoded.width <= 0 || decoded.height <= 0 ||
    image_width == 0 || image_height == 0 || grid_width <= 0 || grid_height <= 0)
  {
    if (validity) {
      *validity = DepthValidity{};
    }
    return;
  }
  uint32_t valid = 0;
  for (int gy = 0; gy < grid_height; ++gy) {
    const double y_img = (gy + 0.5) * static_cast<double>(image_height) / grid_height;
    const double sy = y_img / static_cast<double>(image_height) *
      static_cast<double>(decoded.height) - 0.5;
    for (int gx = 0; gx < grid_width; ++gx) {
      const double x_img = (gx + 0.5) * static_cast<double>(image_width) / grid_width;
      const double sx = x_img / static_cast<double>(image_width) *
        static_cast<double>(decoded.width) - 0.5;
      const float v = bilinear_valid_depth(decoded.depth, decoded.width, decoded.height, sx, sy);
      depth[static_cast<size_t>(gy) * grid_width + gx] = v;
      if (v > 0.0f) {
        valid++;
      }
    }
  }
  if (validity) {
    validity->total_pixels = static_cast<uint32_t>(grid_width * grid_height);
    validity->valid_pixels = valid;
    validity->valid_ratio = validity->total_pixels > 0 ?
      static_cast<double>(valid) / static_cast<double>(validity->total_pixels) : 0.0;
    validity->valid = valid > 0;
  }
}

void make_publish_depth_mm(
  const std::vector<float> & grid_depth, int grid_width, int grid_height,
  uint32_t publish_width, uint32_t publish_height, std::vector<uint16_t> & out)
{
  out.assign(static_cast<size_t>(publish_width) * publish_height, 0);
  if (grid_width <= 0 || grid_height <= 0 || publish_width == 0 || publish_height == 0 ||
    grid_depth.size() < static_cast<size_t>(grid_width) * grid_height)
  {
    return;
  }
  for (uint32_t py = 0; py < publish_height; ++py) {
    const double u = (py + 0.5) * grid_height / publish_height - 0.5;
    const int y0 = std::max(0, std::min(grid_height - 1, static_cast<int>(std::floor(u))));
    const int y1 = std::min(grid_height - 1, y0 + 1);
    const double fy = std::max(0.0, std::min(1.0, u - y0));
    for (uint32_t px = 0; px < publish_width; ++px) {
      const double v = (px + 0.5) * grid_width / publish_width - 0.5;
      const int x0 = std::max(0, std::min(grid_width - 1, static_cast<int>(std::floor(v))));
      const int x1 = std::min(grid_width - 1, x0 + 1);
      const double fx = std::max(0.0, std::min(1.0, v - x0));
      const float q00 = grid_depth[static_cast<size_t>(y0) * grid_width + x0];
      const float q01 = grid_depth[static_cast<size_t>(y0) * grid_width + x1];
      const float q10 = grid_depth[static_cast<size_t>(y1) * grid_width + x0];
      const float q11 = grid_depth[static_cast<size_t>(y1) * grid_width + x1];
      const bool all_valid = q00 > 0.0f && q01 > 0.0f && q10 > 0.0f && q11 > 0.0f;
      float value = 0.0f;
      if (all_valid) {
        const float top = static_cast<float>(q00 * (1.0 - fx) + q01 * fx);
        const float bot = static_cast<float>(q10 * (1.0 - fx) + q11 * fx);
        value = static_cast<float>(top * (1.0 - fy) + bot * fy);
      } else {
        const int nx = fx < 0.5 ? x0 : x1;
        const int ny = fy < 0.5 ? y0 : y1;
        value = grid_depth[static_cast<size_t>(ny) * grid_width + nx];
        if (!(value > 0.0f)) {
          value = q00 > 0.0f ? q00 : (q01 > 0.0f ? q01 : (q10 > 0.0f ? q10 :
            (q11 > 0.0f ? q11 : 0.0f)));
        }
      }
      if (value > 0.0f) {
        const double mm = std::round(static_cast<double>(value) * 1000.0);
        out[static_cast<size_t>(py) * publish_width + px] = static_cast<uint16_t>(
          std::max(0.0, std::min(65535.0, mm)));
      }
    }
  }
}
}  // namespace robot_webrtc::av
