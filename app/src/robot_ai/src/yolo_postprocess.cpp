// yolo_postprocess.cpp — YOLOv8 decode + 稳定 DFL softmax + TopK + NMS
#include "robot_ai/yolo_postprocess.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>
#include <vector>

namespace robot_ai {
namespace {

constexpr uint32_t kClasses = 80;
constexpr uint32_t kDflLength = 16;
constexpr size_t kCandidateTopK = 300;
constexpr size_t kMaxDetections = 128;

bool checkedMul(size_t a, size_t b, size_t& out) {
  if (a != 0 && b > std::numeric_limits<size_t>::max() / a) return false;
  out = a * b;
  return true;
}

bool validateTensor(
    const TensorView& tensor, uint32_t channels, uint32_t grid_h, uint32_t grid_w,
    size_t& row_stride, std::string& error) {
  if (!tensor.data || tensor.dims[0] != 1 || tensor.dims[1] != channels ||
      tensor.dims[2] != grid_h || tensor.dims[3] != grid_w || grid_h == 0 || grid_w == 0) {
    error = "输出必须是 [1,C,H,W]，且三分支的 H/W 与预期通道一致";
    return false;
  }
  row_stride = tensor.width_stride == 0 ? grid_w : tensor.width_stride;
  if (row_stride < grid_w) {
    error = "输出 width_stride 小于 W";
    return false;
  }
  size_t rows = 0;
  size_t required = 0;
  if (!checkedMul(channels, grid_h, rows) || !checkedMul(rows, row_stride, required)) {
    error = "输出元素数乘法溢出";
    return false;
  }
  if (tensor.element_count < required) {
    error = "输出 buffer 截断: 需要 " + std::to_string(required) + " 个 float，实际 " +
            std::to_string(tensor.element_count);
    return false;
  }
  return true;
}

bool computeDfl(const float* tensor, float box[4]) {
  for (size_t side = 0; side < 4; ++side) {
    const float* logits = tensor + side * kDflLength;
    float max_logit = -std::numeric_limits<float>::infinity();
    for (size_t i = 0; i < kDflLength; ++i) {
      if (!std::isfinite(logits[i])) return false;
      max_logit = std::max(max_logit, logits[i]);
    }
    double exp_sum = 0.0;
    double weighted_sum = 0.0;
    for (size_t i = 0; i < kDflLength; ++i) {
      // 减最大值，避免大正数 exp 溢出；double 累加降低长分支误差。
      const double e = std::exp(static_cast<double>(logits[i] - max_logit));
      exp_sum += e;
      weighted_sum += e * static_cast<double>(i);
    }
    if (!std::isfinite(exp_sum) || exp_sum <= 0.0 || !std::isfinite(weighted_sum)) return false;
    box[side] = static_cast<float>(weighted_sum / exp_sum);
    if (!std::isfinite(box[side])) return false;
  }
  return true;
}

float intersectionOverUnion(const Detection& a, const Detection& b) {
  const float iw = std::max(0.0f, std::min(a.x2, b.x2) - std::max(a.x1, b.x1));
  const float ih = std::max(0.0f, std::min(a.y2, b.y2) - std::max(a.y1, b.y1));
  const float intersection = iw * ih;
  const float area_a = (a.x2 - a.x1) * (a.y2 - a.y1);
  const float area_b = (b.x2 - b.x1) * (b.y2 - b.y1);
  const float union_area = area_a + area_b - intersection;
  return std::isfinite(union_area) && union_area > 0.0f ? intersection / union_area : 0.0f;
}

void nmsPerClass(std::vector<Detection>& candidates, float threshold,
                 std::vector<Detection>& results) {
  std::stable_sort(candidates.begin(), candidates.end(), [](const Detection& a, const Detection& b) {
    return a.confidence > b.confidence;
  });
  if (candidates.size() > kCandidateTopK) candidates.resize(kCandidateTopK);
  std::vector<bool> suppressed(candidates.size(), false);
  for (size_t i = 0; i < candidates.size() && results.size() < kMaxDetections; ++i) {
    if (suppressed[i]) continue;
    results.push_back(candidates[i]);
    for (size_t j = i + 1; j < candidates.size(); ++j) {
      if (!suppressed[j] && candidates[i].class_id == candidates[j].class_id &&
          intersectionOverUnion(candidates[i], candidates[j]) > threshold) {
        suppressed[j] = true;
      }
    }
  }
}

}  // namespace

bool yolo_postprocess(
    const std::array<TensorView, 9>& outputs,
    const LetterboxTransform& letterbox,
    int model_w, int model_h,
    int img_w, int img_h,
    float conf_threshold,
    float nms_threshold,
    std::vector<Detection>& results,
    std::string& error) {
  results.clear();
  if (model_w <= 0 || model_h <= 0 || img_w <= 0 || img_h <= 0 ||
      !std::isfinite(letterbox.scale_x) || !std::isfinite(letterbox.scale_y) ||
      letterbox.scale_x <= 0.0f || letterbox.scale_y <= 0.0f ||
      letterbox.pad_x < 0 || letterbox.pad_y < 0 || letterbox.pad_x >= model_w ||
      letterbox.pad_y >= model_h || !std::isfinite(conf_threshold) ||
      !std::isfinite(nms_threshold) || conf_threshold < 0.0f || conf_threshold > 1.0f ||
      nms_threshold < 0.0f || nms_threshold > 1.0f) {
    error = "非法模型/图像尺寸、letterbox 参数或阈值";
    return false;
  }

  std::array<size_t, 9> row_strides{};
  std::array<uint32_t, 3> strides{};
  for (size_t branch = 0; branch < 3; ++branch) {
    const size_t base = branch * 3;
    const uint32_t grid_h = outputs[base].dims[2];
    const uint32_t grid_w = outputs[base].dims[3];
    if (grid_h == 0 || grid_w == 0 || model_w % grid_w != 0 || model_h % grid_h != 0) {
      error = "模型尺寸必须能被各输出网格整除";
      return false;
    }
    const uint32_t stride_x = static_cast<uint32_t>(model_w) / grid_w;
    const uint32_t stride_y = static_cast<uint32_t>(model_h) / grid_h;
    if (stride_x != stride_y) {
      error = "YOLO 输出网格的 X/Y stride 不一致";
      return false;
    }
    strides[branch] = stride_x;
    if (!validateTensor(outputs[base], 4 * kDflLength, grid_h, grid_w,
                        row_strides[base], error) ||
        !validateTensor(outputs[base + 1], kClasses, grid_h, grid_w,
                        row_strides[base + 1], error) ||
        !validateTensor(outputs[base + 2], 1, grid_h, grid_w,
                        row_strides[base + 2], error)) {
      return false;
    }
  }

  std::vector<Detection> candidates;
  for (size_t branch = 0; branch < 3; ++branch) {
    const size_t base = branch * 3;
    const TensorView& box = outputs[base];
    const TensorView& score = outputs[base + 1];
    const TensorView& sum = outputs[base + 2];
    const uint32_t grid_h = box.dims[2];
    const uint32_t grid_w = box.dims[3];
    const size_t box_plane = static_cast<size_t>(grid_h) * row_strides[base];
    const size_t score_plane = static_cast<size_t>(grid_h) * row_strides[base + 1];
    for (uint32_t gy = 0; gy < grid_h; ++gy) {
      for (uint32_t gx = 0; gx < grid_w; ++gx) {
        const size_t box_offset = static_cast<size_t>(gy) * row_strides[base] + gx;
        const size_t score_offset = static_cast<size_t>(gy) * row_strides[base + 1] + gx;
        const size_t sum_offset = static_cast<size_t>(gy) * row_strides[base + 2] + gx;
        if (!std::isfinite(sum.data[sum_offset]) || sum.data[sum_offset] < conf_threshold) {
          continue;
        }

        float max_score = -std::numeric_limits<float>::infinity();
        int max_class = -1;
        bool finite_scores = true;
        for (uint32_t c = 0; c < kClasses; ++c) {
          const float value = score.data[c * score_plane + score_offset];
          if (!std::isfinite(value)) {
            finite_scores = false;
            break;
          }
          if (value > max_score) {
            max_score = value;
            max_class = static_cast<int>(c);
          }
        }
        if (!finite_scores || max_class < 0 || max_score < conf_threshold) continue;

        std::array<float, 4 * kDflLength> logits{};
        for (size_t k = 0; k < logits.size(); ++k) {
          logits[k] = box.data[k * box_plane + box_offset];
        }
        std::array<float, 4> dfl{};
        if (!computeDfl(logits.data(), dfl.data())) continue;
        const float center_x = (static_cast<float>(gx) + 0.5f) * strides[branch];
        const float center_y = (static_cast<float>(gy) + 0.5f) * strides[branch];
        Detection d;
        d.x1 = center_x - dfl[0] * strides[branch];
        d.y1 = center_y - dfl[1] * strides[branch];
        d.x2 = center_x + dfl[2] * strides[branch];
        d.y2 = center_y + dfl[3] * strides[branch];
        d.class_id = max_class;
        d.confidence = max_score;
        if (!std::isfinite(d.x1) || !std::isfinite(d.y1) || !std::isfinite(d.x2) ||
            !std::isfinite(d.y2) || d.x2 <= d.x1 || d.y2 <= d.y1) {
          continue;
        }
        candidates.push_back(d);
      }
    }
  }

  // 先在模型坐标做 TopK 和 NMS，避免 letterbox 逆变换影响 IoU 的候选选择。
  nmsPerClass(candidates, nms_threshold, results);
  for (auto& d : results) {
    d.x1 = (d.x1 - letterbox.pad_x) / letterbox.scale_x;
    d.y1 = (d.y1 - letterbox.pad_y) / letterbox.scale_y;
    d.x2 = (d.x2 - letterbox.pad_x) / letterbox.scale_x;
    d.y2 = (d.y2 - letterbox.pad_y) / letterbox.scale_y;
    if (!std::isfinite(d.x1) || !std::isfinite(d.y1) || !std::isfinite(d.x2) ||
        !std::isfinite(d.y2)) {
      error = "letterbox 逆变换产生非有限坐标";
      results.clear();
      return false;
    }
    d.x1 = std::clamp(d.x1, 0.0f, static_cast<float>(img_w));
    d.x2 = std::clamp(d.x2, 0.0f, static_cast<float>(img_w));
    d.y1 = std::clamp(d.y1, 0.0f, static_cast<float>(img_h));
    d.y2 = std::clamp(d.y2, 0.0f, static_cast<float>(img_h));
  }
  results.erase(std::remove_if(results.begin(), results.end(), [](const Detection& d) {
    return d.x2 <= d.x1 || d.y2 <= d.y1;
  }), results.end());
  error.clear();
  return true;
}

}  // namespace robot_ai
