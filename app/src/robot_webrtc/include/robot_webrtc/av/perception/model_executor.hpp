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
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "robot_webrtc/av/perception/model_output.hpp"

namespace robot_webrtc::av
{
enum class ModelKind : uint8_t
{
  kSeg = 0,
  kDepth = 1,
};

const char * model_kind_name(ModelKind kind);

// Input resize policy.  Seg uses letterbox (114 grey border); depth uses
// stretch.  Both are described by the same transform so post-processing can
// invert the mapping with the values stored next to each result.
enum class InputMode : uint8_t
{
  kLetterbox = 0,
  kStretch = 1,
};

const char * input_mode_name(InputMode mode);

struct ModelSpec
{
  ModelKind kind = ModelKind::kSeg;
  std::string model_path;
  std::string model_name;
  uint32_t input_width = 640;
  uint32_t input_height = 640;
  InputMode input_mode = InputMode::kLetterbox;
  uint8_t letterbox_value = 114;
  // RKNN core mask: 0 = AUTO, 1/2/4 = CORE_0/1/2, 3/6/7 = combined.
  int32_t core_mask = 0;
  bool dup_context = false;
  // Expected native output shapes, in the order reported by RKNN.  Empty
  // means accept the model's contract (the model-specific element count
  // check still runs in the executor).
  std::vector<std::vector<int32_t>> expected_output_dims;
};

// Geometry of the resize applied before the model input was written.
struct InputTransform
{
  InputMode mode = InputMode::kLetterbox;
  uint32_t src_width = 0;
  uint32_t src_height = 0;
  uint32_t dst_width = 0;
  uint32_t dst_height = 0;
  uint32_t resized_width = 0;
  uint32_t resized_height = 0;
  int32_t pad_left = 0;
  int32_t pad_top = 0;
  double scale_x = 1.0;
  double scale_y = 1.0;
};

// Ultralytics-compatible letterbox (grey border 114) or plain stretch.
InputTransform compute_input_transform(
  const ModelSpec & spec, uint32_t src_width, uint32_t src_height);

// Borrowed host-visible NV12 view of one stabilized frame.  The stage owns
// the bytes for the duration of prepareInput(); an executor must not keep the
// pointer after returning.
struct FrameView
{
  const uint8_t * data = nullptr;
  size_t size = 0;
  uint32_t width = 0;
  uint32_t height = 0;
  uint32_t stride = 0;
  uint32_t aligned_height = 0;
  size_t uv_offset = 0;
  uint64_t frame_id = 0;
  int64_t capture_ts_mono_ns = 0;
};

// One independently usable model context.  A context is owned and used by
// exactly one worker thread; prepareInput() writes the model input (RGA on
// the board) and run() performs the blocking inference and copies the native
// outputs into host-owned tensors.
class ModelExecutor
{
public:
  virtual ~ModelExecutor() = default;
  virtual bool load(const ModelSpec & spec, std::string & error) = 0;
  virtual const char * backend() const = 0;
  virtual bool prepareInput(const FrameView & view, std::string & error) = 0;
  virtual bool run(RawModelOutput & out, std::string & error) = 0;
  // Create an additional context for the same model with its own IO memory
  // (rknn_dup_context on the board).  Returns nullptr when unsupported, in
  // which case the caller falls back to factory + load.
  virtual std::unique_ptr<ModelExecutor> duplicate(
    int32_t core_mask, std::string & error) const
  {
    (void)core_mask;
    (void)error;
    return nullptr;
  }
};

using ModelExecutorFactory = std::function<std::unique_ptr<ModelExecutor>(
      const ModelSpec & spec, std::string & error)>;

// Default factory: real RKNN/RGA backend on the board; on hosts without the
// vendor stack it still returns an executor whose load() fails with a clear
// reason, so the AV node reports perception as unavailable.
ModelExecutorFactory make_default_model_executor_factory();

// Core mask list for one model's workers, e.g. "auto,auto", "0,1",
// "7,7" or "0+1,2".  Each comma-separated token is one worker:
// auto = AUTO, 0/1/2 = CORE_0/1/2, 0+1+2 = CORE_0_1_2, 3/6/7 = the combined
// mask, all = CORE_0_1_2.  A single token is repeated for all workers.
std::vector<int32_t> parse_core_mask_list(
  const std::string & text, size_t workers, std::string & error);

}  // namespace robot_webrtc::av
