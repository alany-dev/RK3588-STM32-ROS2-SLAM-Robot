// rknn_engine.cpp — RAII wrapper for RKNN C API
#include "robot_ai/rknn_engine.hpp"

#include <cstdio>
#include <cstring>
#include <limits>
#include <new>
#include <vector>

namespace robot_ai {
namespace {

bool checkedMul(size_t a, size_t b, size_t& out) {
  if (a != 0 && b > std::numeric_limits<size_t>::max() / a) return false;
  out = a * b;
  return true;
}

bool tensorElements(const rknn_tensor_attr& attr, size_t& elements) {
  if (attr.n_dims != 4 || attr.dims[0] != 1 || attr.dims[1] == 0 ||
      attr.dims[2] == 0 || attr.dims[3] == 0) {
    return false;
  }
  size_t value = attr.dims[0];
  for (int i = 1; i < 4; ++i) {
    if (!checkedMul(value, attr.dims[i], value)) return false;
  }
  elements = value;
  return true;
}

}  // namespace

RknnEngine::~RknnEngine() { release(); }

bool RknnEngine::init(const std::string& model_path, rknn_core_mask core_mask) {
  release();
  auto fail = [this](const char* message) {
    fprintf(stderr, "[rknn_engine] %s\n", message);
    release();
    return false;
  };

  FILE* fp = fopen(model_path.c_str(), "rb");
  if (!fp) {
    fprintf(stderr, "[rknn_engine] Cannot open model: %s\n", model_path.c_str());
    return false;
  }
  if (fseek(fp, 0, SEEK_END) != 0) {
    fclose(fp);
    return fail("Cannot seek model");
  }
  const long end = ftell(fp);
  if (end <= 0 || static_cast<unsigned long>(end) > std::numeric_limits<uint32_t>::max()) {
    fclose(fp);
    return fail("Model is empty or too large for RKNN");
  }
  rewind(fp);
  const size_t model_size = static_cast<size_t>(end);
  std::vector<uint8_t> model_data(model_size);
  if (fread(model_data.data(), 1, model_size, fp) != model_size) {
    fclose(fp);
    return fail("Short read while loading model");
  }
  fclose(fp);

  const int init_ret = rknn_init(&ctx_, model_data.data(), static_cast<uint32_t>(model_size), 0, nullptr);
  if (init_ret < 0) {
    fprintf(stderr, "[rknn_engine] rknn_init failed: %d\n", init_ret);
    ctx_ = 0;
    return false;
  }
  const int core_ret = rknn_set_core_mask(ctx_, core_mask);
  if (core_ret < 0) {
    fprintf(stderr, "[rknn_engine] set_core_mask failed: %d\n", core_ret);
    release();
    return false;
  }
  if (rknn_query(ctx_, RKNN_QUERY_IN_OUT_NUM, &io_num_, sizeof(io_num_)) < 0) {
    return fail("query IN_OUT_NUM failed");
  }
  if (io_num_.n_input != 1 || io_num_.n_output != 9) {
    fprintf(stderr, "[rknn_engine] Expected 1 input and 9 outputs, got %u and %u\n",
            io_num_.n_input, io_num_.n_output);
    release();
    return false;
  }

  input_attr_.index = 0;
  if (rknn_query(ctx_, RKNN_QUERY_INPUT_ATTR, &input_attr_, sizeof(input_attr_)) < 0) {
    return fail("query INPUT_ATTR failed");
  }
  size_t input_elements = 0;
  if (input_attr_.fmt != RKNN_TENSOR_NHWC || input_attr_.dims[3] != 3 ||
      !tensorElements(input_attr_, input_elements) ||
      input_elements > std::numeric_limits<uint32_t>::max() ||
      (input_attr_.n_elems != 0 && input_attr_.n_elems != input_elements)) {
    return fail("Input must be static 4D NHWC [1,H,W,3] with checked size");
  }

  is_quant_ = input_attr_.type == RKNN_TENSOR_UINT8 || input_attr_.type == RKNN_TENSOR_INT8;
  fprintf(stderr,
          "[rknn_engine] Input: NHWC [%u,%u,%u,%u], type=%d, size=%u, zp=%d, scale=%f\n",
          input_attr_.dims[0], input_attr_.dims[1], input_attr_.dims[2], input_attr_.dims[3],
          input_attr_.type, input_attr_.size, input_attr_.zp, input_attr_.scale);

  memset(inputs_, 0, sizeof(inputs_));
  inputs_[0].index = 0;
  inputs_[0].fmt = RKNN_TENSOR_NHWC;
  inputs_[0].type = RKNN_TENSOR_UINT8;
  inputs_[0].size = static_cast<uint32_t>(input_elements);

  for (int i = 0; i < 9; ++i) {
    output_attrs_[i] = {};
    output_attrs_[i].index = i;
    if (rknn_query(ctx_, RKNN_QUERY_OUTPUT_ATTR, &output_attrs_[i], sizeof(output_attrs_[i])) < 0) {
      return fail("query OUTPUT_ATTR failed");
    }
    const auto& attr = output_attrs_[i];
    size_t compact_elements = 0;
    if (attr.fmt != RKNN_TENSOR_NCHW || !tensorElements(attr, compact_elements) ||
        (attr.n_elems != 0 && attr.n_elems != compact_elements) ||
        (attr.w_stride != 0 && attr.w_stride < attr.dims[3])) {
      return fail("Output must be 4D NCHW with valid dimensions and width stride");
    }
    size_t rows = 0;
    size_t strided_elements = 0;
    const size_t width_stride = attr.w_stride == 0 ? attr.dims[3] : attr.w_stride;
    if (!checkedMul(attr.dims[1], attr.dims[2], rows) ||
        !checkedMul(rows, width_stride, strided_elements) ||
        strided_elements > std::numeric_limits<uint32_t>::max() / sizeof(float)) {
      return fail("Output strided size overflow");
    }
    const int branch = i / 3;
    const int kind = i % 3;
    const uint32_t expected_channels = kind == 0 ? 64 : (kind == 1 ? 80 : 1);
    if (attr.dims[1] != expected_channels ||
        (kind > 0 && (attr.dims[2] != output_attrs_[branch * 3].dims[2] ||
                      attr.dims[3] != output_attrs_[branch * 3].dims[3]))) {
      return fail("Expected each branch to be box[64], class[80], score_sum[1]");
    }
    if (kind == 0 && (attr.dims[1] / 4 != 16 || attr.dims[1] % 4 != 0 ||
                      input_attr_.dims[1] % attr.dims[2] != 0 ||
                      input_attr_.dims[2] % attr.dims[3] != 0 ||
                      input_attr_.dims[1] / attr.dims[2] !=
                          input_attr_.dims[2] / attr.dims[3])) {
      return fail("DFL must be 16 and output grid strides must be square");
    }
    outputs_[i] = {};
    outputs_[i].want_float = 1;
    outputs_[i].index = i;
  }

  input_buf_ = new (std::nothrow) uint8_t[inputs_[0].size];
  if (!input_buf_) return fail("alloc input buffer failed");
  initialized_ = true;
  printf("[rknn_engine] Init OK: %dx%d, 1 input, 9 outputs (quant=%d)\n",
         input_width(), input_height(), is_quant_ ? 1 : 0);
  return true;
}

bool RknnEngine::run(const uint8_t* img_data) {
  if (!initialized_ || !img_data || !input_buf_) return false;
  releaseOutputs();
  memcpy(input_buf_, img_data, inputs_[0].size);
  inputs_[0].buf = input_buf_;
  int ret = rknn_inputs_set(ctx_, 1, inputs_);
  if (ret < 0) {
    fprintf(stderr, "[rknn_engine] inputs_set failed: %d\n", ret);
    return false;
  }
  ret = rknn_run(ctx_, nullptr);
  if (ret < 0) {
    fprintf(stderr, "[rknn_engine] run failed: %d\n", ret);
    return false;
  }
  ret = rknn_outputs_get(ctx_, 9, outputs_, nullptr);
  if (ret < 0) {
    fprintf(stderr, "[rknn_engine] outputs_get failed: %d\n", ret);
    return false;
  }
  outputs_live_ = true;
  for (int i = 0; i < 9; ++i) {
    if (!outputs_[i].buf || outputs_[i].size == 0 || outputs_[i].size % sizeof(float) != 0) {
      fprintf(stderr, "[rknn_engine] invalid FP32 output buffer at index %d\n", i);
      return false;
    }
  }
  return true;
}

void RknnEngine::releaseOutputs() {
  if (ctx_ != 0 && outputs_live_) rknn_outputs_release(ctx_, 9, outputs_);
  outputs_live_ = false;
  for (int i = 0; i < 9; ++i) {
    outputs_[i].buf = nullptr;
    outputs_[i].size = 0;
  }
}

void RknnEngine::release() {
  releaseOutputs();
  delete[] input_buf_;
  input_buf_ = nullptr;
  if (ctx_ != 0) {
    rknn_destroy(ctx_);
    ctx_ = 0;
  }
  initialized_ = false;
  is_quant_ = false;
  io_num_ = {};
  input_attr_ = {};
  memset(inputs_, 0, sizeof(inputs_));
  memset(output_attrs_, 0, sizeof(output_attrs_));
  memset(outputs_, 0, sizeof(outputs_));
}

}  // namespace robot_ai
