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
// YOLO26n-seg 640 letterbox CPU postprocess (reference decoder + optimization variants).
//
// Mirrors tools/npu/yolo26/eval_seg_board.py:
//   - detections layout [rows, anchors] (rows = 4 box + nc scores + 32 mask coeffs),
//     as stored by RKNN native output [1,116,8400] (channel-major).
//   - prototypes layout NHWC [H,W,C] (RKNN native) or NCHW [C,H,W] (standard API).
//   - conf 0.001 (class score max, strict >), class-aware NMS IoU 0.7, max_det 300,
//     mask logits = coeff @ proto, bilinear 160->640, letterbox crop, bilinear -> image,
//     threshold 0.0, crop to the detection box, drop empty masks.
//
// Default options reproduce the WP0 reference behavior bit-for-bit (MaskMode::kImage,
// 1 thread, no SIMD, no output reuse). Optimization variants are opt-in:
//   MaskMode::kModel -> threshold the letterbox-canvas (640) patch (no image upsample)
//   MaskMode::kProto -> threshold logits directly in proto grid (160)
//   threads > 1     -> persistent worker pool parallel over detections
//   simd            -> NEON f16 detection conversion + NHWC coeff dot (build with
//                      -march=armv8.2-a+fp16; scalar fallback otherwise)
//   fast_bilinear   -> separable two-pass bilinear resize (bit-identical to 2D form)
//   reuse_output    -> recycle mask buffers from the caller's output vector
//
// No third-party dependencies. Float math follows the Python reference:
//   * candidate boxes / NMS / scores in float32,
//   * per-detection letterbox inversion (ox1 etc.) in float64,
//   * proto logits and the two bilinear resizes in float32.
#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

#include "robot_webrtc/common/time/clock.hpp"

namespace robot_webrtc::av
{

struct SegLetterbox
{
  int img_w = 0;
  int img_h = 0;
  int new_w = 0;
  int new_h = 0;
  int pad_l = 0;
  int pad_t = 0;
  int input_w = 640;  // model input canvas (proto upsampled to this size)
  int input_h = 640;
};

enum class ScalarType { kF16, kF32 };
enum class ProtoLayout { kNHWC, kNCHW };
// Output mask coordinate space.
enum class MaskSpace { kImage = 0, kModel = 1, kProto = 2 };
// Mask computation resolution/space.
enum class MaskMode { kImage = 0, kModel = 1, kProto = 2 };
// Optional worker affinity (Linux cores; RK3588: 0-3 A55, 4-7 A76).
enum class AffinityMode { kNone = 0, kA55 = 1, kA76 = 2, kAll = 3 };

struct SegTensor
{
  const void * data = nullptr;
  size_t bytes = 0;
  ScalarType type = ScalarType::kF16;
};

struct SegPostOptions
{
  float conf_thres = 0.001f;
  float iou_thres = 0.7f;
  int max_det = 300;
  float mask_thres = 0.0f;
  int nc = 80;
  int n_coeff = 32;
  bool want_masks = true;
  MaskMode mask_mode = MaskMode::kImage;  // default: reference image-space masks
  int threads = 1;                        // >1 parallel over detections
  bool simd = false;                      // NEON helpers: f16->f32 det, NHWC coeff dot
  bool fast_bilinear = false;             // separable (bit-identical) bilinear resize
  bool reuse_output = false;              // recycle mask buffers from out
  bool profile = false;                   // fill SegDecodeStats phase timings
  AffinityMode worker_affinity = AffinityMode::kNone;
  common::NowFn now_fn = common::monotonic_now_ns;
};

struct SegDetection
{
  double x1 = 0.0, y1 = 0.0, x2 = 0.0, y2 = 0.0;  // original image coordinates
  float score = 0.0f;
  int cls = -1;                                    // 0..nc-1 (COCO category mapping by caller)
  int mask_x0 = 0, mask_y0 = 0, mask_w = 0, mask_h = 0;
  std::vector<uint8_t> mask;  // mask_h * mask_w, row-major, 0/1, cropped to box
  MaskSpace mask_space = MaskSpace::kImage;
};

struct SegDecodeStats
{
  int anchors = 0;
  int rows = 0;
  int above_conf = 0;
  int after_nms = 0;
  int emitted = 0;
  int skipped_invalid_box = 0;
  int skipped_empty_mask = 0;
  // Profile timings (ms); populated when SegPostOptions::profile is true.
  double total_ms = 0.0;
  double scan_ms = 0.0;       // class max + boxes/finite/coeff scan
  double cand_ms = 0.0;       // candidate build + pre-NMS sort/topk
  double nms_ms = 0.0;        // class grouping + NMS + max_det
  double transform_ms = 0.0;  // inverse letterbox + clipping per kept box
  double map_ms = 0.0;        // bilinear coordinate maps (mask)
  double dot_ms = 0.0;        // coeff x proto logits
  double up1_ms = 0.0;        // proto -> model canvas bilinear patch
  double alloc_ms = 0.0;      // mask allocation/zeroing
  double up2_ms = 0.0;        // canvas -> image bilinear + threshold (or direct threshold)
  double emit_ms = 0.0;       // output vector pushes (moves)
};

class SegDecoder
{
public:
  struct Impl;
  explicit SegDecoder(const SegPostOptions & options = {});
  ~SegDecoder();
  SegDecoder(const SegDecoder &) = delete;
  SegDecoder & operator=(const SegDecoder &) = delete;

  // det: [4+nc+n_coeff, anchors] row-major.
  // proto: n_coeff x proto_h x proto_w, layout NHWC [H,W,C] or NCHW [C,H,W].
  // lb: letterbox parameters (img/new/pad + canvas size).
  // out: cleared and filled with detections that survive box filters and non-empty masks.
  bool decode(
    const SegTensor & det, int anchors, const SegTensor & proto, int proto_h,
    int proto_w, ProtoLayout proto_layout, const SegLetterbox & lb,
    std::vector<SegDetection> & out, SegDecodeStats * stats = nullptr);

private:
  Impl * impl_;
};

// Compact identifier for logging/reporting.
const char * postprocess_name();

}  // namespace robot_webrtc::av
