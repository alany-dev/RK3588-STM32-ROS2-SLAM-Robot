// YOLO26n-seg 640 letterbox CPU postprocess (reference decoder).
//
// Mirrors tools/npu/yolo26/eval_seg_board.py:
//   - detections layout [rows, anchors] (rows = 4 box + nc scores + 32 mask coeffs),
//     as stored by RKNN native output [1,116,8400] (channel-major).
//   - prototypes layout NHWC [H,W,C] (RKNN native) or NCHW [C,H,W] (standard API).
//   - conf 0.001 (class score max, strict >), class-aware NMS IoU 0.7, max_det 300,
//     mask logits = coeff @ proto, bilinear 160->640, letterbox crop, bilinear -> image,
//     threshold 0.0, crop to the detection box, drop empty masks.
//
// No third-party dependencies. Float math follows the Python reference:
//   * candidate boxes / NMS / scores in float32,
//   * per-detection letterbox inversion (ox1 etc.) in float64,
//   * proto logits and the two bilinear resizes in float32.
#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

namespace yolo26 {

struct Letterbox {
  int img_w = 0;
  int img_h = 0;
  int new_w = 0;
  int new_h = 0;
  int pad_l = 0;
  int pad_t = 0;
  int input_w = 640;  // model input canvas (proto upsampled to this size)
  int input_h = 640;
};

enum class ScalarType { F16, F32 };
enum class ProtoLayout { NHWC, NCHW };

struct RawTensor {
  const void* data = nullptr;
  size_t bytes = 0;
  ScalarType type = ScalarType::F16;
};

struct SegPostOptions {
  float conf_thres = 0.001f;
  float iou_thres = 0.7f;
  int max_det = 300;
  float mask_thres = 0.0f;
  int nc = 80;
  int n_coeff = 32;
  bool want_masks = true;
};

struct SegDetection {
  double x1 = 0.0, y1 = 0.0, x2 = 0.0, y2 = 0.0;  // original image coordinates
  float score = 0.0f;
  int cls = -1;                                    // 0..nc-1 (COCO category mapping by caller)
  int mask_x0 = 0, mask_y0 = 0, mask_w = 0, mask_h = 0;
  std::vector<uint8_t> mask;  // mask_h * mask_w, row-major, 0/1, cropped to box
};

struct SegDecodeStats {
  int anchors = 0;
  int rows = 0;
  int above_conf = 0;
  int after_nms = 0;
  int emitted = 0;
  int skipped_invalid_box = 0;
  int skipped_empty_mask = 0;
};

class SegDecoder {
 public:
  struct Impl;
  explicit SegDecoder(const SegPostOptions& options = {});
  ~SegDecoder();
  SegDecoder(const SegDecoder&) = delete;
  SegDecoder& operator=(const SegDecoder&) = delete;

  // det: [4+nc+n_coeff, anchors] row-major.
  // proto: n_coeff x proto_h x proto_w, layout NHWC [H,W,C] or NCHW [C,H,W].
  // lb: letterbox parameters (img/new/pad + canvas size).
  // out: cleared and filled with detections that survive box filters and non-empty masks.
  bool decode(const RawTensor& det, int anchors, const RawTensor& proto, int proto_h,
              int proto_w, ProtoLayout proto_layout, const Letterbox& lb,
              std::vector<SegDetection>& out, SegDecodeStats* stats = nullptr);

 private:
  Impl* impl_;
};

// Compact identifier for logging/reporting.
const char* postprocess_name();

}  // namespace yolo26
