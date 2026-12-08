// yolo_postprocess.hpp — 纯 C++ YOLOv8 RKNN 后处理
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace robot_ai {

struct Detection {
  float x1 = 0.0f, y1 = 0.0f, x2 = 0.0f, y2 = 0.0f;
  int class_id = -1;
  float confidence = 0.0f;
};

// want_float=1 的 NCHW 输出视图。element_count 来自实际 RKNN buffer size / 4。
struct TensorView {
  const float* data = nullptr;
  std::array<uint32_t, 4> dims{};  // N,C,H,W
  size_t element_count = 0;
  uint32_t width_stride = 0;       // 0 表示等于 W；否则不得小于 W
};

// resize 因整数取整可能让 X/Y 实际比例略有不同，逆变换必须分别使用。
struct LetterboxTransform {
  float scale_x = 1.0f;
  float scale_y = 1.0f;
  int pad_x = 0;
  int pad_y = 0;
};

// 固定 3 scales × {box[64], class[80], score_sum[1]}，DFL 长度严格为 16。
// 候选先按置信度保留 TopK，再做分类 NMS，最后逆 letterbox 并裁剪到原图。
bool yolo_postprocess(
    const std::array<TensorView, 9>& outputs,
    const LetterboxTransform& letterbox,
    int model_w, int model_h,
    int img_w, int img_h,
    float conf_threshold,
    float nms_threshold,
    std::vector<Detection>& results,
    std::string& error);

}  // namespace robot_ai
