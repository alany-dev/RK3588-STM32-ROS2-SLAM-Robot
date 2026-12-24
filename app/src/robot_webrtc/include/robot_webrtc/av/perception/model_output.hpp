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
#include <vector>

namespace robot_webrtc::av
{
// Element type of a raw model output tensor.  The inference stage copies the
// native RKNN output layout (compact NHWC for the NPU models) without decoding
// it; post-processing (ticket 20) interprets dims/type/dequantization.
enum class TensorDtype : uint8_t
{
  kFloat16 = 0,
  kFloat32 = 1,
  kInt8 = 2,
  kUint8 = 3,
};

inline uint32_t tensor_dtype_bytes(TensorDtype dtype)
{
  switch (dtype) {
    case TensorDtype::kFloat16: return 2;
    case TensorDtype::kFloat32: return 4;
    case TensorDtype::kInt8: return 1;
    case TensorDtype::kUint8: return 1;
  }
  return 0;
}

const char * tensor_dtype_name(TensorDtype dtype);

// One raw output tensor owned by the inference stage.  `bytes` is the exact
// buffer copied from the bound native output memory (size_with_stride).
struct RawTensor
{
  std::string name;
  std::vector<int32_t> dims;
  TensorDtype dtype = TensorDtype::kFloat16;
  // Native output geometry reported by RKNN.  `bytes` is the compact
  // size_with_stride buffer; when w_stride exceeds the logical width (or
  // h_stride the logical height), post-processing must step by these strides
  // instead of assuming a packed tensor.
  uint32_t w_stride = 0;
  uint32_t h_stride = 0;
  uint32_t size_with_stride = 0;
  std::vector<uint8_t> bytes;
  // Per-tensor affine dequantization parameters reported by RKNN for INT8
  // outputs; unused for FP16/FP32.
  float scale = 1.0f;
  int32_t zero_point = 0;

  uint64_t elements() const;
};

// Outputs of one model run (seg: detections + prototypes; depth: depth map).
struct RawModelOutput
{
  bool ok = false;
  std::string error;
  std::vector<RawTensor> tensors;
};
}  // namespace robot_webrtc::av
