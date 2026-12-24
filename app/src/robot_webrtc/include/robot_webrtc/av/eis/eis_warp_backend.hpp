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
#include <memory>
#include <string>

#include "robot_webrtc/av/eis/eis_math.hpp"
#include "robot_webrtc/av/eis/eis_stabilizer.hpp"
#include "robot_webrtc/av/frame/frame_pool.hpp"

namespace robot_webrtc::av
{
struct EisWarpParams
{
  CameraIntrinsics intrinsics;
  uint32_t source_width = 0;
  uint32_t source_height = 0;
  uint32_t source_stride = 0;
  uint32_t source_uv_offset = 0;
  uint32_t output_width = 0;
  uint32_t output_height = 0;
  uint32_t output_stride = 0;
  uint32_t output_aligned_height = 0;
  uint32_t output_uv_offset = 0;
  uint32_t rows = 0;
  Mat3 row_matrices[kMaxEisWarpRows];
};

struct EisWarpRequest
{
  const FrameLease & input;
  const FrameLease & output;
  EisWarpParams params;
};

// Device seam for the EIS warp.  Production uses the Mali/GLES backend;
// host tests inject a fake backend.
class WarpBackend
{
public:
  virtual ~WarpBackend() = default;
  virtual const char * name() const = 0;
  virtual bool init(std::string & error) = 0;
  virtual bool warp(const EisWarpRequest & request, std::string & error) = 0;
  virtual void shutdown() = 0;
};

std::unique_ptr<WarpBackend> make_gpu_eis_warp_backend(const std::string & device);
}  // namespace robot_webrtc::av
