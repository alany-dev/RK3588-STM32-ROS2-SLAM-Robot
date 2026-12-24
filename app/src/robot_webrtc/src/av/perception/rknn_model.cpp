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
#include <cstdint>
#include <cstring>
#include <fstream>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "robot_webrtc/av/perception/model_executor.hpp"
#include "robot_webrtc/features.hpp"

#if ROBOT_WEBRTC_HAVE_RKNN && ROBOT_WEBRTC_HAVE_RGA

#include <rknn_api.h>
#include <rga/im2d.h>

namespace robot_webrtc::av
{
namespace
{
bool read_model_file(const std::string & path, std::vector<uint8_t> & out, std::string & error)
{
  std::ifstream file(path, std::ios::binary);
  if (!file) {
    error = "cannot open model file: " + path;
    return false;
  }
  file.seekg(0, std::ios::end);
  const std::streamoff size = file.tellg();
  if (size <= 0) {
    error = "model file is empty: " + path;
    return false;
  }
  file.seekg(0, std::ios::beg);
  out.resize(static_cast<size_t>(size));
  file.read(reinterpret_cast<char *>(out.data()), size);
  if (!file) {
    error = "failed to read model file: " + path;
    return false;
  }
  return true;
}

TensorDtype map_dtype(rknn_tensor_type type, bool & ok)
{
  ok = true;
  switch (type) {
    case RKNN_TENSOR_FLOAT32: return TensorDtype::kFloat32;
    case RKNN_TENSOR_FLOAT16: return TensorDtype::kFloat16;
    case RKNN_TENSOR_INT8: return TensorDtype::kInt8;
    case RKNN_TENSOR_UINT8: return TensorDtype::kUint8;
    default:
      ok = false;
      return TensorDtype::kFloat16;
  }
}

uint64_t count_elements(const std::vector<int32_t> & dims)
{
  uint64_t count = 1;
  for (const int32_t dim : dims) {
    if (dim <= 0) {
      return 0;
    }
    count *= static_cast<uint64_t>(dim);
  }
  return count;
}

class RknnModelExecutor : public ModelExecutor
{
public:
  RknnModelExecutor() = default;
  ~RknnModelExecutor() override {release();}
  RknnModelExecutor(const RknnModelExecutor &) = delete;
  RknnModelExecutor & operator=(const RknnModelExecutor &) = delete;

  bool load(const ModelSpec & spec, std::string & error) override
  {
    spec_ = spec;
    std::vector<uint8_t> model;
    if (!read_model_file(spec.model_path, model, error)) {
      return false;
    }
    const int ret = rknn_init(&ctx_, model.data(), model.size(), 0, nullptr);
    if (ret != 0) {
      error = "rknn_init failed: " + std::to_string(ret);
      ctx_ = 0;
      return false;
    }
    if (!post_init(spec.core_mask, error)) {
      release();
      return false;
    }
    loaded_ = true;
    return true;
  }

  std::unique_ptr<ModelExecutor> duplicate(
    int32_t core_mask, std::string & error) const override
  {
    if (!loaded_) {
      error = "rknn_dup_context: base context is not loaded";
      return nullptr;
    }
    auto copy = std::make_unique<RknnModelExecutor>();
    copy->spec_ = spec_;
    rknn_context base = ctx_;
    const int ret = rknn_dup_context(&base, &copy->ctx_);
    if (ret != 0) {
      error = "rknn_dup_context failed: " + std::to_string(ret);
      return nullptr;
    }
    if (!copy->post_init(core_mask, error)) {
      copy->release();
      return nullptr;
    }
    copy->loaded_ = true;
    return copy;
  }

  const char * backend() const override {return "rknn";}

  bool prepareInput(const FrameView & view, std::string & error) override
  {
    if (!loaded_ || !in_mem_) {
      error = "model is not loaded";
      return false;
    }
    if (view.data == nullptr || view.width == 0 || view.height == 0 ||
      view.stride < view.width || view.aligned_height < view.height)
    {
      error = "invalid frame view";
      return false;
    }
    const InputTransform transform =
      compute_input_transform(spec_, view.width, view.height);
    rga_buffer_t dst = wrapbuffer_fd_t(
      in_mem_->fd,
      static_cast<int>(spec_.input_width),
      static_cast<int>(spec_.input_height),
      static_cast<int>(input_w_stride_),
      static_cast<int>(spec_.input_height),
      RK_FORMAT_RGB_888);
    rga_buffer_t src = wrapbuffer_virtualaddr_t(
      const_cast<uint8_t *>(view.data),
      static_cast<int>(view.width),
      static_cast<int>(view.height),
      static_cast<int>(view.stride),
      static_cast<int>(view.aligned_height),
      RK_FORMAT_YCbCr_420_SP);
    im_rect srect{0, 0, static_cast<int>(view.width), static_cast<int>(view.height)};
    im_rect drect{
      transform.pad_left,
      transform.pad_top,
      static_cast<int>(transform.resized_width),
      static_cast<int>(transform.resized_height)};
    im_rect prect{0, 0, 0, 0};
    rga_buffer_t pattern{};
    if (spec_.input_mode == InputMode::kLetterbox) {
      const uint32_t value = spec_.letterbox_value;
      const int color = static_cast<int>((value << 16) | (value << 8) | value);
      const im_rect full{
        0, 0, static_cast<int>(spec_.input_width),
        static_cast<int>(spec_.input_height)};
      const IM_STATUS fill = imfill(dst, full, color, 1);
      if (fill != IM_STATUS_SUCCESS) {
        error = std::string("RGA imfill failed: ") + imStrError_t(fill);
        return false;
      }
    }
    const IM_STATUS status = improcess(
      src, dst, pattern, srect, drect, prect, -1, nullptr, nullptr, 0);
    if (status != IM_STATUS_SUCCESS) {
      error = std::string("RGA improcess failed: ") + imStrError_t(status);
      return false;
    }
    return true;
  }

  bool run(RawModelOutput & out, std::string & error) override
  {
    out = RawModelOutput{};
    if (!loaded_) {
      error = "model is not loaded";
      return false;
    }
    const int ret = rknn_run(ctx_, nullptr);
    if (ret != 0) {
      error = "rknn_run failed: " + std::to_string(ret);
      return false;
    }
    RawModelOutput result;
    result.ok = true;
    result.tensors.reserve(out_attrs_.size());
    for (size_t i = 0; i < out_attrs_.size(); ++i) {
      const rknn_tensor_attr & attr = out_attrs_[i];
      rknn_tensor_mem * mem = out_mems_[i];
      RawTensor tensor;
      tensor.name = attr.name;
      tensor.dims.reserve(attr.n_dims);
      for (uint32_t d = 0; d < attr.n_dims; ++d) {
        tensor.dims.push_back(attr.dims[d]);
      }
      bool dtype_ok = true;
      tensor.dtype = map_dtype(attr.type, dtype_ok);
      if (!dtype_ok) {
        error = "unsupported RKNN output dtype for tensor " + tensor.name;
        return false;
      }
      size_t bytes = attr.size_with_stride != 0 ? attr.size_with_stride : attr.size;
      if (mem == nullptr || mem->virt_addr == nullptr) {
        error = "RKNN output memory is not mapped";
        return false;
      }
      if (mem->size != 0 && bytes > mem->size) {
        bytes = mem->size;
      }
      const uint8_t * begin = static_cast<const uint8_t *>(mem->virt_addr);
      tensor.bytes.assign(begin, begin + bytes);
      tensor.scale = attr.scale;
      tensor.zero_point = attr.zp;
      result.tensors.push_back(std::move(tensor));
    }
    out = std::move(result);
    return true;
  }

private:
  bool post_init(int32_t core_mask, std::string & error)
  {
    core_mask_ = core_mask;
    rknn_input_output_num io{};
    const int num_ret = rknn_query(ctx_, RKNN_QUERY_IN_OUT_NUM, &io, sizeof(io));
    if (num_ret != 0 || io.n_input != 1 || io.n_output == 0) {
      error = "unexpected model IO: inputs=" + std::to_string(io.n_input) +
        " outputs=" + std::to_string(io.n_output);
      return false;
    }
    io_ = io;
    if (rknn_set_core_mask(
        ctx_, static_cast<rknn_core_mask>(core_mask)) != 0)
    {
      error = "rknn_set_core_mask failed";
      return false;
    }
    rknn_tensor_attr native_input{};
    native_input.index = 0;
    if (rknn_query(
        ctx_, RKNN_QUERY_NATIVE_INPUT_ATTR, &native_input,
        sizeof(native_input)) != 0)
    {
      error = "RKNN_QUERY_NATIVE_INPUT_ATTR failed";
      return false;
    }
    if (native_input.n_dims != 4 || native_input.fmt != RKNN_TENSOR_NHWC) {
      error = "only NHWC 4D model inputs are supported";
      return false;
    }
    const uint32_t dim_a = native_input.dims[1];
    const uint32_t dim_b = native_input.dims[2];
    const uint32_t channels = native_input.dims[3];
    if (channels != 3) {
      error = "model input must have 3 channels";
      return false;
    }
    // RKNN native dims follow the native (NHWC) layout, but older runtime
    // builds have reported the spatial axes swapped.  Pick the ordering
    // that matches the configured input geometry and fail loudly otherwise.
    uint32_t input_h = 0;
    uint32_t input_w = 0;
    if (dim_a == spec_.input_height && dim_b == spec_.input_width) {
      input_h = dim_a;
      input_w = dim_b;
    } else if (dim_a == spec_.input_width && dim_b == spec_.input_height) {
      input_h = dim_b;
      input_w = dim_a;
    } else {
      error = "model input dims [" + std::to_string(native_input.dims[0]) + "," +
        std::to_string(dim_a) + "," + std::to_string(dim_b) + "," +
        std::to_string(channels) + "] do not match configured " +
        std::to_string(spec_.input_width) + "x" + std::to_string(spec_.input_height);
      return false;
    }
    input_w_stride_ = native_input.w_stride != 0 ? native_input.w_stride : input_w;
    if (input_w_stride_ < input_w || ((input_w_stride_ * 3u) % 16u) != 0) {
      error = "model input stride is not 16-byte aligned";
      return false;
    }
    in_attr_ = native_input;
    in_attr_.type = RKNN_TENSOR_UINT8;
    in_attr_.fmt = RKNN_TENSOR_NHWC;
    in_attr_.pass_through = 0;
    in_attr_.h_stride = 0;
    const uint32_t input_bytes = input_h * input_w_stride_ * 3u;
    in_attr_.size = input_bytes;
    in_attr_.size_with_stride = input_bytes;
    in_attr_.n_elems = input_bytes;
    in_mem_ = rknn_create_mem(ctx_, in_attr_.size_with_stride);
    if (in_mem_ == nullptr) {
      error = "rknn_create_mem(input) failed";
      return false;
    }
    if (rknn_set_io_mem(ctx_, in_mem_, &in_attr_) != 0) {
      error = "rknn_set_io_mem(input) failed";
      return false;
    }
    out_attrs_.resize(io.n_output);
    out_mems_.assign(io.n_output, nullptr);
    for (uint32_t i = 0; i < io.n_output; ++i) {
      rknn_tensor_attr attr{};
      attr.index = i;
      if (rknn_query(
          ctx_, RKNN_QUERY_NATIVE_NHWC_OUTPUT_ATTR, &attr, sizeof(attr)) != 0)
      {
        error = "RKNN_QUERY_NATIVE_NHWC_OUTPUT_ATTR failed for output " +
          std::to_string(i);
        return false;
      }
      rknn_tensor_mem * mem = rknn_create_mem(ctx_, attr.size_with_stride);
      if (mem == nullptr) {
        error = "rknn_create_mem(output " + std::to_string(i) + ") failed";
        return false;
      }
      out_attrs_[i] = attr;
      out_mems_[i] = mem;
      if (rknn_set_io_mem(ctx_, mem, &out_attrs_[i]) != 0) {
        error = "rknn_set_io_mem(output " + std::to_string(i) + ") failed";
        return false;
      }
    }
    return validate_output_contract(error);
  }

  bool validate_output_contract(std::string & error) const
  {
    if (!spec_.expected_output_dims.empty()) {
      if (spec_.expected_output_dims.size() != out_attrs_.size()) {
        error = "model output count does not match expected_output_dims";
        return false;
      }
      for (size_t i = 0; i < out_attrs_.size(); ++i) {
        std::vector<int32_t> actual;
        for (uint32_t d = 0; d < out_attrs_[i].n_dims; ++d) {
          actual.push_back(out_attrs_[i].dims[d]);
        }
        if (actual != spec_.expected_output_dims[i]) {
          error = "model output " + std::to_string(i) + " dims do not match the contract";
          return false;
        }
      }
      return true;
    }
    auto dims_of = [this](size_t index) {
        std::vector<int32_t> dims;
        for (uint32_t d = 0; d < out_attrs_[index].n_dims; ++d) {
          dims.push_back(out_attrs_[index].dims[d]);
        }
        return dims;
      };
    if (spec_.kind == ModelKind::kSeg) {
      if (out_attrs_.size() != 2) {
        error = "seg model must expose 2 outputs (detections, prototypes)";
        return false;
      }
      const uint64_t detections = count_elements(dims_of(0));
      const uint64_t prototypes = count_elements(dims_of(1));
      const uint64_t expected_proto =
        static_cast<uint64_t>(spec_.input_width / 4u) *
        static_cast<uint64_t>(spec_.input_height / 4u) * 32u;
      if (detections == 0 || detections % 116u != 0 ||
        prototypes != expected_proto)
      {
        error = "seg output contract mismatch: detections=" +
          std::to_string(detections) + " prototypes=" +
          std::to_string(prototypes);
        return false;
      }
      return true;
    }
    if (out_attrs_.size() != 1) {
      error = "depth model must expose 1 output";
      return false;
    }
    const uint64_t depth = count_elements(dims_of(0));
    const uint64_t expected_depth =
      static_cast<uint64_t>(spec_.input_width) *
      static_cast<uint64_t>(spec_.input_height);
    if (depth != expected_depth) {
      error = "depth output contract mismatch: elements=" +
        std::to_string(depth) + " expected=" + std::to_string(expected_depth);
      return false;
    }
    return true;
  }

  void release()
  {
    if (ctx_ != 0) {
      if (in_mem_ != nullptr) {
        rknn_destroy_mem(ctx_, in_mem_);
        in_mem_ = nullptr;
      }
      for (auto * mem : out_mems_) {
        if (mem != nullptr) {
          rknn_destroy_mem(ctx_, mem);
        }
      }
      out_mems_.clear();
      rknn_destroy(ctx_);
      ctx_ = 0;
    }
    loaded_ = false;
  }

  ModelSpec spec_;
  rknn_context ctx_ = 0;
  rknn_input_output_num io_{};
  rknn_tensor_attr in_attr_{};
  std::vector<rknn_tensor_attr> out_attrs_;
  rknn_tensor_mem * in_mem_ = nullptr;
  std::vector<rknn_tensor_mem *> out_mems_;
  uint32_t input_w_stride_ = 0;
  int32_t core_mask_ = 0;
  bool loaded_ = false;
};

}  // namespace

std::unique_ptr<ModelExecutor> create_rknn_model_executor(
  const ModelSpec & spec, std::string & error)
{
  (void)spec;
  (void)error;
  return std::make_unique<RknnModelExecutor>();
}
}  // namespace robot_webrtc::av

#endif  // ROBOT_WEBRTC_HAVE_RKNN && ROBOT_WEBRTC_HAVE_RGA
