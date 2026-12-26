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

#include "robot_webrtc/av/perception/model_output.hpp"
#include "robot_webrtc/av/perception/perception_types.hpp"

namespace robot_webrtc::av
{
// Decoded metric depth at the depth model output resolution (640x480 for the
// selected YOLO26n-depth INT8 model).  Values are metres; invalid entries are
// set to 0.0f.  Valid range follows the production gate: (0.001, 100) m.
struct DecodedDepth
{
  bool ok = false;
  std::string error;
  int width = 0;
  int height = 0;
  std::vector<float> depth;
  DepthValidity validity;
};

// Dequantizes the single native depth output tensor.  Supports compact NHWC
// [1,H,W,1] / [1,H,W] / [H,W] (the selected models' contract), FP16/F32 and
// affine INT8/UINT8 outputs.  Non-compact stride layouts are rejected
// explicitly instead of being decoded silently wrong.
bool decode_depth_output(
  const RawModelOutput & output, uint32_t expected_width, uint32_t expected_height,
  DecodedDepth & out);

// Resamples the model-resolution depth back to the fusion grid.  The depth
// model input is a stretch resize of the stabilized frame, so source pixel
// centres map through the image normalized coordinate; invalid samples stay
// 0.0f and are excluded from the median/plane stages.
void downsample_depth_to_grid(
  const DecodedDepth & decoded, uint32_t image_width, uint32_t image_height,
  int grid_width, int grid_height, std::vector<float> & depth, DepthValidity * validity);

// Downsample the fusion-grid metric depth to the av-perception wire grid
// (<= 192x108), encoded as little-endian uint16 millimetres; 0 marks invalid.
void make_publish_depth_mm(
  const std::vector<float> & grid_depth, int grid_width, int grid_height,
  uint32_t publish_width, uint32_t publish_height, std::vector<uint16_t> & out);
}  // namespace robot_webrtc::av
