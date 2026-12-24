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
#include "robot_webrtc/av/perception/model_executor.hpp"

#include <algorithm>
#include <cmath>
#include <string>
#include <utility>

#include "robot_webrtc/features.hpp"

#if ROBOT_WEBRTC_HAVE_RKNN && ROBOT_WEBRTC_HAVE_RGA
namespace robot_webrtc::av
{
std::unique_ptr<ModelExecutor> create_rknn_model_executor(
  const ModelSpec & spec, std::string & error);
}  // namespace robot_webrtc::av
#endif

namespace robot_webrtc::av
{
namespace
{
std::string trim_copy(const std::string & value)
{
  const size_t begin = value.find_first_not_of(" \t");
  if (begin == std::string::npos) {
    return std::string();
  }
  const size_t end = value.find_last_not_of(" \t");
  return value.substr(begin, end - begin + 1);
}

bool parse_worker_mask(const std::string & token, int32_t & mask)
{
  const std::string text = trim_copy(token);
  if (text.empty() || text == "auto") {
    mask = 0;
    return true;
  }
  if (text == "all") {
    mask = 7;
    return true;
  }
  if (text.find('+') != std::string::npos) {
    int32_t combined = 0;
    size_t pos = 0;
    while (pos <= text.size()) {
      const size_t plus = text.find('+', pos);
      const std::string part = trim_copy(
        text.substr(pos, plus == std::string::npos ? std::string::npos : plus - pos));
      int32_t one = 0;
      if (!parse_worker_mask(part, one)) {
        return false;
      }
      combined |= one;
      if (plus == std::string::npos) {
        break;
      }
      pos = plus + 1;
    }
    mask = combined;
    return true;
  }
  if (text.size() != 1 || text[0] < '0' || text[0] > '9') {
    return false;
  }
  switch (text[0]) {
    case '0': mask = 1; return true;
    case '1': mask = 2; return true;
    case '2': mask = 4; return true;
    case '3': mask = 3; return true;
    case '6': mask = 6; return true;
    case '7': mask = 7; return true;
    default: return false;
  }
}
}  // namespace

const char * model_kind_name(ModelKind kind)
{
  return kind == ModelKind::kSeg ? "seg" : "depth";
}

const char * input_mode_name(InputMode mode)
{
  return mode == InputMode::kStretch ? "stretch" : "letterbox";
}

InputTransform compute_input_transform(
  const ModelSpec & spec, uint32_t src_width, uint32_t src_height)
{
  InputTransform transform;
  transform.mode = spec.input_mode;
  transform.src_width = src_width;
  transform.src_height = src_height;
  transform.dst_width = spec.input_width;
  transform.dst_height = spec.input_height;
  if (spec.input_width == 0 || spec.input_height == 0 ||
    src_width == 0 || src_height == 0)
  {
    transform.resized_width = spec.input_width;
    transform.resized_height = spec.input_height;
    return transform;
  }
  if (spec.input_mode == InputMode::kStretch) {
    transform.resized_width = spec.input_width;
    transform.resized_height = spec.input_height;
    transform.scale_x =
      static_cast<double>(spec.input_width) / static_cast<double>(src_width);
    transform.scale_y =
      static_cast<double>(spec.input_height) / static_cast<double>(src_height);
    return transform;
  }
  const double scale = std::min(
    static_cast<double>(spec.input_width) / static_cast<double>(src_width),
    static_cast<double>(spec.input_height) / static_cast<double>(src_height));
  const int64_t round_w = static_cast<int64_t>(std::lround(src_width * scale));
  const int64_t round_h = static_cast<int64_t>(std::lround(src_height * scale));
  const int64_t new_w = std::max<int64_t>(1, std::min<int64_t>(round_w, spec.input_width));
  const int64_t new_h = std::max<int64_t>(1, std::min<int64_t>(round_h, spec.input_height));
  const double dw =
    (static_cast<double>(spec.input_width) - static_cast<double>(new_w)) / 2.0;
  const double dh =
    (static_cast<double>(spec.input_height) - static_cast<double>(new_h)) / 2.0;
  // Ultralytics letterbox: top = round(dh - 0.1), left = round(dw - 0.1).
  int64_t left = static_cast<int64_t>(std::lround(dw - 0.1));
  int64_t top = static_cast<int64_t>(std::lround(dh - 0.1));
  left = std::max<int64_t>(0, std::min<int64_t>(left, spec.input_width - new_w));
  top = std::max<int64_t>(0, std::min<int64_t>(top, spec.input_height - new_h));
  transform.resized_width = static_cast<uint32_t>(new_w);
  transform.resized_height = static_cast<uint32_t>(new_h);
  transform.pad_left = static_cast<int32_t>(left);
  transform.pad_top = static_cast<int32_t>(top);
  transform.scale_x = static_cast<double>(new_w) / static_cast<double>(src_width);
  transform.scale_y = static_cast<double>(new_h) / static_cast<double>(src_height);
  return transform;
}

std::vector<int32_t> parse_core_mask_list(
  const std::string & text, size_t workers, std::string & error)
{
  if (workers == 0) {
    error = "worker count must be at least 1";
    return std::vector<int32_t>();
  }
  std::vector<int32_t> masks;
  size_t pos = 0;
  while (true) {
    const size_t comma = text.find(',', pos);
    const std::string token = trim_copy(
      text.substr(pos, comma == std::string::npos ? std::string::npos : comma - pos));
    int32_t mask = 0;
    if (!parse_worker_mask(token, mask)) {
      error = "invalid core mask token '" + token + "'";
      return std::vector<int32_t>();
    }
    masks.push_back(mask);
    if (comma == std::string::npos) {
      break;
    }
    pos = comma + 1;
  }
  if (masks.size() == 1) {
    masks.assign(workers, masks.front());
  } else if (masks.size() != workers) {
    error = "core mask list has " + std::to_string(masks.size()) +
      " entries for " + std::to_string(workers) + " workers";
    return std::vector<int32_t>();
  }
  return masks;
}

ModelExecutorFactory make_default_model_executor_factory()
{
  return [](
    const ModelSpec & spec, std::string & error) -> std::unique_ptr<ModelExecutor> {
#if ROBOT_WEBRTC_HAVE_RKNN && ROBOT_WEBRTC_HAVE_RGA
           return create_rknn_model_executor(spec, error);
#else
           (void)spec;
           error = "perception backend unavailable: robot_webrtc built without RKNN and RGA";
           return nullptr;
#endif
         };
}
}  // namespace robot_webrtc::av
