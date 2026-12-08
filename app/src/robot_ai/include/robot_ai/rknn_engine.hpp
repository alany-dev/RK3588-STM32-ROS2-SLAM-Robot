// rknn_engine.hpp — RAII wrapper for RKNN C API
#pragma once

#include <cstddef>
#include <cstdint>
#include <string>

#include "robot_ai/rknn_api.h"

namespace robot_ai {

class RknnEngine {
public:
  RknnEngine() = default;
  ~RknnEngine();

  RknnEngine(const RknnEngine&) = delete;
  RknnEngine& operator=(const RknnEngine&) = delete;

  bool init(const std::string& model_path, rknn_core_mask core_mask = RKNN_NPU_CORE_AUTO);
  bool run(const uint8_t* img_data);

  int input_width() const { return static_cast<int>(input_attr_.dims[2]); }
  int input_height() const { return static_cast<int>(input_attr_.dims[1]); }
  uint32_t input_size() const { return inputs_[0].size; }
  int num_outputs() const { return static_cast<int>(io_num_.n_output); }

  const rknn_output* output_buf(int i) const { return &outputs_[i]; }
  const rknn_tensor_attr& output_attr(int i) const { return output_attrs_[i]; }
  bool is_quantized() const { return is_quant_; }

  void release();

private:
  void releaseOutputs();

  rknn_context ctx_ = 0;
  rknn_input inputs_[1] = {};
  rknn_output outputs_[9] = {};
  rknn_tensor_attr output_attrs_[9] = {};
  rknn_tensor_attr input_attr_ = {};
  rknn_input_output_num io_num_ = {};
  uint8_t* input_buf_ = nullptr;
  bool outputs_live_ = false;
  bool initialized_ = false;
  bool is_quant_ = false;
};

}  // namespace robot_ai
