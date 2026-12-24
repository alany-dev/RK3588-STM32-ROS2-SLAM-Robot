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
#include "robot_webrtc/av/perception/model_output.hpp"

namespace robot_webrtc::av
{
const char * tensor_dtype_name(TensorDtype dtype)
{
  switch (dtype) {
    case TensorDtype::kFloat16: return "fp16";
    case TensorDtype::kFloat32: return "fp32";
    case TensorDtype::kInt8: return "int8";
    case TensorDtype::kUint8: return "uint8";
  }
  return "unknown";
}

uint64_t RawTensor::elements() const
{
  const uint32_t width = tensor_dtype_bytes(dtype);
  if (width == 0) {
    return 0;
  }
  uint64_t count = 1;
  for (const int32_t dim : dims) {
    if (dim <= 0) {
      return 0;
    }
    count *= static_cast<uint64_t>(dim);
  }
  return bytes.size() / width >= count ? count : bytes.size() / width;
}
}  // namespace robot_webrtc::av
