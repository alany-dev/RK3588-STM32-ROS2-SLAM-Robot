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
#include "robot_webrtc/av/perception/perception_processor.hpp"

#include <algorithm>
#include <cmath>
#include <deque>
#include <map>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

#include "robot_webrtc/av/perception/depth_decode.hpp"
#include "robot_webrtc/common/metrics/latency_stats.hpp"

namespace robot_webrtc::av
{
namespace
{
double ms_between(int64_t from_ns, int64_t to_ns)
{
  return to_ns > from_ns ? static_cast<double>(to_ns - from_ns) * 1e-6 : 0.0;
}

bool class_allowed(const std::vector<int> & filter, int cls)
{
  if (filter.empty()) {
    return is_dynamic_class(cls);
  }
  return std::find(filter.begin(), filter.end(), cls) != filter.end();
}

SegPostOptions make_seg_options(const PerceptionProcessorConfig & config)
{
  SegPostOptions options;
  options.conf_thres = config.seg_conf_threshold;
  options.iou_thres = config.seg_iou_threshold;
  options.max_det = config.seg_max_det;
  options.nc = config.seg_nc;
  options.n_coeff = config.seg_n_coeff;
  options.want_masks = config.seg_want_masks;
  options.mask_mode = config.seg_mask_mode;
  options.threads = config.seg_threads;
  options.simd = config.seg_simd;
  options.fast_bilinear = config.seg_fast_bilinear;
  options.reuse_output = config.seg_reuse_output;
  options.worker_affinity = config.seg_worker_affinity;
  options.now_fn = config.now_fn;
  return options;
}

PerceptionIntrinsics resolve_intrinsics(
  const PerceptionProcessorConfig & config, const FrameMeta & meta,
  std::string & source)
{
  source = "none";
  PerceptionIntrinsics k;
  if (meta.width == 0 || meta.height == 0) {
    return k;
  }
  if (config.use_frame_k_stab && meta.eis.valid) {
    const double fx = meta.eis.k_stab[0];
    const double fy = meta.eis.k_stab[4];
    const double cx = meta.eis.k_stab[2];
    const double cy = meta.eis.k_stab[5];
    if (std::isfinite(fx) && std::isfinite(fy) && std::isfinite(cx) &&
      std::isfinite(cy) && fx > 1.0 && fy > 1.0 && cx >= 0.0 && cy >= 0.0 &&
      cx <= static_cast<double>(meta.width) + 1.0 &&
      cy <= static_cast<double>(meta.height) + 1.0)
    {
      k.valid = true;
      k.fx = fx;
      k.fy = fy;
      k.cx = cx;
      k.cy = cy;
      k.width = meta.width;
      k.height = meta.height;
      source = "k_stab";
      return k;
    }
  }
  if (std::isfinite(config.fallback_fx) && std::isfinite(config.fallback_fy) &&
    std::isfinite(config.fallback_cx) && std::isfinite(config.fallback_cy) &&
    config.fallback_fx > 1.0 && config.fallback_fy > 1.0 &&
    config.fallback_cx >= 0.0 && config.fallback_cy >= 0.0 &&
    config.fallback_cx <= static_cast<double>(meta.width) + 1.0 &&
    config.fallback_cy <= static_cast<double>(meta.height) + 1.0)
  {
    k.valid = true;
    k.fx = config.fallback_fx;
    k.fy = config.fallback_fy;
    k.cx = config.fallback_cx;
    k.cy = config.fallback_cy;
    k.width = meta.width;
    k.height = meta.height;
    source = "config";
  }
  return k;
}

bool decode_seg_outputs(
  const PerceptionFrameResult & frame, SegDecoder & decoder,
  const PerceptionProcessorConfig & config, std::vector<SegDetection> & out,
  std::string & error)
{
  if (!frame.seg.ok) {
    error = frame.seg.error.empty() ? "seg inference failed" : frame.seg.error;
    return false;
  }
  if (frame.seg.tensors.size() != 2) {
    error = "seg model must expose detections + prototypes (2 outputs); got " +
      std::to_string(frame.seg.tensors.size());
    return false;
  }
  const RawTensor & det = frame.seg.tensors[0];
  const RawTensor & proto = frame.seg.tensors[1];
  if ((det.dtype != TensorDtype::kFloat16 && det.dtype != TensorDtype::kFloat32) ||
    (proto.dtype != TensorDtype::kFloat16 && proto.dtype != TensorDtype::kFloat32))
  {
    error = "seg decoder requires FP16/FP32 native outputs";
    return false;
  }
  const int rows = 4 + config.seg_nc + config.seg_n_coeff;
  int anchors = 0;
  if (det.dims.size() == 3) {
    if (det.dims[1] != rows) {
      error = "seg detections layout is not [1,rows,anchors]";
      return false;
    }
    anchors = det.dims[2];
  } else if (det.dims.size() == 2) {
    if (det.dims[0] != rows) {
      error = "seg detections layout is not [rows,anchors]";
      return false;
    }
    anchors = det.dims[1];
  } else {
    error = "unsupported seg detections dims";
    return false;
  }
  if (anchors <= 0) {
    error = "seg detections anchors invalid";
    return false;
  }
  const size_t det_bytes = static_cast<size_t>(rows) * anchors *
    tensor_dtype_bytes(det.dtype);
  if (det.bytes.size() < det_bytes) {
    error = "seg detections bytes truncated";
    return false;
  }
  if ((det.w_stride != 0 && det.w_stride != static_cast<uint32_t>(anchors)) ||
    (det.h_stride != 0 && det.h_stride != static_cast<uint32_t>(rows)))
  {
    error = "unsupported padded seg detections stride";
    return false;
  }
  const uint32_t proto_h = frame.seg_transform.dst_height / 4;
  const uint32_t proto_w = frame.seg_transform.dst_width / 4;
  if (proto_h == 0 || proto_w == 0) {
    error = "seg input geometry missing";
    return false;
  }
  ProtoLayout layout = ProtoLayout::kNHWC;
  if (proto.dims.size() == 4) {
    const bool proto_nhwc = proto.dims[1] == static_cast<int32_t>(proto_h) &&
      proto.dims[2] == static_cast<int32_t>(proto_w) &&
      proto.dims[3] == config.seg_n_coeff;
    const bool proto_nchw = proto.dims[1] == config.seg_n_coeff &&
      proto.dims[2] == static_cast<int32_t>(proto_h) &&
      proto.dims[3] == static_cast<int32_t>(proto_w);
    if (proto_nhwc) {
      layout = ProtoLayout::kNHWC;
    } else if (proto_nchw) {
      layout = ProtoLayout::kNCHW;
    } else {
      error = "seg prototypes dims do not match input/4 x n_coeff";
      return false;
    }
  } else {
    error = "unsupported seg prototypes dims";
    return false;
  }
  const size_t proto_bytes = static_cast<size_t>(config.seg_n_coeff) *
    proto_h * proto_w * tensor_dtype_bytes(proto.dtype);
  if (proto.bytes.size() < proto_bytes) {
    error = "seg prototypes bytes truncated";
    return false;
  }
  if ((proto.w_stride != 0 && proto.w_stride != proto_w) ||
    (proto.h_stride != 0 && proto.h_stride != proto_h))
  {
    error = "unsupported padded seg prototypes stride";
    return false;
  }
  SegTensor det_view;
  det_view.data = det.bytes.data();
  det_view.bytes = det_bytes;
  det_view.type = det.dtype == TensorDtype::kFloat16 ? ScalarType::kF16 : ScalarType::kF32;
  SegTensor proto_view;
  proto_view.data = proto.bytes.data();
  proto_view.bytes = proto_bytes;
  proto_view.type = proto.dtype == TensorDtype::kFloat16 ? ScalarType::kF16 : ScalarType::kF32;
  SegLetterbox lb;
  lb.img_w = frame.seg_transform.src_width;
  lb.img_h = frame.seg_transform.src_height;
  lb.new_w = frame.seg_transform.resized_width;
  lb.new_h = frame.seg_transform.resized_height;
  lb.pad_l = frame.seg_transform.pad_left;
  lb.pad_t = frame.seg_transform.pad_top;
  lb.input_w = frame.seg_transform.dst_width > 0 ?
    static_cast<int>(frame.seg_transform.dst_width) : 640;
  lb.input_h = frame.seg_transform.dst_height > 0 ?
    static_cast<int>(frame.seg_transform.dst_height) : 640;
  if (lb.img_w <= 0 || lb.img_h <= 0 || lb.new_w <= 0 || lb.new_h <= 0) {
    error = "seg letterbox transform missing";
    return false;
  }
  if (!decoder.decode(
      det_view, anchors, proto_view, static_cast<int>(proto_h),
      static_cast<int>(proto_w), layout, lb, out, nullptr))
  {
    error = "seg decoder rejected outputs";
    return false;
  }
  return true;
}

bool seg_mask_sample(
  const SegDetection & det, const InputTransform & transform,
  double image_x, double image_y)
{
  double sx = image_x;
  double sy = image_y;
  if (det.mask_space != MaskSpace::kImage) {
    const double canvas_x = transform.src_width > 0 ?
      image_x * static_cast<double>(transform.resized_width) /
      static_cast<double>(transform.src_width) + transform.pad_left : image_x;
    const double canvas_y = transform.src_height > 0 ?
      image_y * static_cast<double>(transform.resized_height) /
      static_cast<double>(transform.src_height) + transform.pad_top : image_y;
    if (det.mask_space == MaskSpace::kModel) {
      sx = canvas_x;
      sy = canvas_y;
    } else {
      const double pw = transform.dst_width > 0 ?
        static_cast<double>(transform.dst_width) / 4.0 : 160.0;
      const double ph = transform.dst_height > 0 ?
        static_cast<double>(transform.dst_height) / 4.0 : 160.0;
      const double cw = transform.dst_width > 0 ?
        static_cast<double>(transform.dst_width) : 640.0;
      const double ch = transform.dst_height > 0 ?
        static_cast<double>(transform.dst_height) : 640.0;
      sx = (canvas_x - transform.pad_left + 0.5) * pw / cw - 0.5;
      sy = (canvas_y - transform.pad_top + 0.5) * ph / ch - 0.5;
    }
  }
  const int mx = static_cast<int>(std::floor(sx)) - det.mask_x0;
  const int my = static_cast<int>(std::floor(sy)) - det.mask_y0;
  if (mx < 0 || my < 0 || mx >= det.mask_w || my >= det.mask_h) {
    return false;
  }
  return det.mask[static_cast<size_t>(my) * det.mask_w + mx] != 0;
}

GridDetection make_grid_detection(
  const TrackerOutput & track, const SegDetection & det,
  const InputTransform & transform, int grid_width, int grid_height)
{
  GridDetection gd;
  gd.track_id = track.track_id;
  gd.cls = det.cls;
  gd.conf = det.score;
  gd.box[0] = det.x1;
  gd.box[1] = det.y1;
  gd.box[2] = det.x2;
  gd.box[3] = det.y2;
  const double sx = transform.src_width > 0 ?
    static_cast<double>(grid_width) / static_cast<double>(transform.src_width) : 1.0;
  const double sy = transform.src_height > 0 ?
    static_cast<double>(grid_height) / static_cast<double>(transform.src_height) : 1.0;
  for (int i = 0; i < 4; ++i) {
    gd.box_grid[i] = gd.box[i] * (i % 2 == 0 ? sx : sy);
  }
  gd.bx0 = std::max(0, static_cast<int>(std::floor(gd.box_grid[0])));
  gd.by0 = std::max(0, static_cast<int>(std::floor(gd.box_grid[1])));
  gd.bx1 = std::min(grid_width - 1, static_cast<int>(std::floor(gd.box_grid[2])));
  gd.by1 = std::min(grid_height - 1, static_cast<int>(std::floor(gd.box_grid[3])));
  if (gd.bx1 < gd.bx0) {
    gd.bx1 = gd.bx0;
  }
  if (gd.by1 < gd.by0) {
    gd.by1 = gd.by0;
  }
  gd.mask_x0 = gd.bx0;
  gd.mask_y0 = gd.by0;
  gd.mask_w = gd.bx1 - gd.bx0 + 1;
  gd.mask_h = gd.by1 - gd.by0 + 1;
  gd.mask.assign(static_cast<size_t>(gd.mask_w) * gd.mask_h, 0);
  for (int gy = gd.by0; gy <= gd.by1; ++gy) {
    const double image_y = (gy + 0.5) * static_cast<double>(transform.src_height) /
      grid_height;
    for (int gx = gd.bx0; gx <= gd.bx1; ++gx) {
      const double image_x = (gx + 0.5) * static_cast<double>(transform.src_width) /
        grid_width;
      if (seg_mask_sample(det, transform, image_x, image_y)) {
        gd.mask[static_cast<size_t>(gy - gd.by0) * gd.mask_w + (gx - gd.bx0)] = 1;
      }
    }
  }
  gd.cut.mask_touch = det.x1 <= 0.5 || det.y1 <= 0.5 ||
    det.x2 >= static_cast<double>(transform.src_width) - 0.5 ||
    det.y2 >= static_cast<double>(transform.src_height) - 0.5;
  return gd;
}

void fill_ego(const RigidTransform & transform, PerceptionEgoMessage & ego)
{
  ego = PerceptionEgoMessage{};
  ego.frame_id = "map";
  ego.valid = rigid_is_valid(transform);
  if (ego.valid) {
    ego.position = transform.translation;
    ego.quaternion = transform.rotation;
  }
}
}  // namespace

struct PerceptionProcessor::Impl
{
  struct TrackInfo
  {
    Target3D target;
    bool has_3d = false;
    double last_obs_ts_s = 0.0;
    int64_t last_obs_ts_ns = 0;
    double last_range_m = 1e9;
    std::vector<TrackSample> samples;
  };

  explicit Impl(PerceptionProcessorConfig config_in)
  : config(std::move(config_in)),
    tracker(config.tracker),
    seg_decoder(make_seg_options(config))
  {
  }

  void clear_3d_and_velocities()
  {
    for (auto & entry : track_infos) {
      entry.second.samples.clear();
      entry.second.has_3d = false;
      entry.second.target = Target3D{};
      entry.second.last_range_m = 1e9;
    }
  }

  PerceptionProcessorConfig config;
  ByteTracker tracker;
  SegDecoder seg_decoder;
  std::vector<SegDetection> seg_detections;
  Rng rng;
  std::map<int, TrackInfo> track_infos;
  bool depth_missing_latched = false;
  PerceptionProcessorStats stats;
  mutable std::mutex mutex;
  common::LatencyStats publish_latency{512};
  common::LatencyStats seg_latency{512};
  common::LatencyStats depth_latency{512};
  common::LatencyStats track_latency{512};
  common::LatencyStats plane_latency{512};
  common::LatencyStats target_latency{512};
  common::LatencyStats speed_latency{512};
  common::LatencyStats compensation_latency{512};
  common::LatencyStats codec_latency{512};
  common::LatencyStats postprocess_latency{512};
  common::LatencyStats fusion_latency{512};
  common::LatencyStats dispatch_wait_latency{512};
};

PerceptionProcessor::PerceptionProcessor(PerceptionProcessorConfig config)
: impl_(std::make_unique<PerceptionProcessor::Impl>(std::move(config)))
{
}

PerceptionProcessor::~PerceptionProcessor() = default;

void PerceptionProcessor::reset()
{
  std::lock_guard<std::mutex> lock(impl_->mutex);
  impl_->tracker.reset();
  impl_->track_infos.clear();
  impl_->seg_detections.clear();
  impl_->depth_missing_latched = false;
  impl_->rng = Rng{};
  impl_->publish_latency.clear();
  impl_->seg_latency.clear();
  impl_->depth_latency.clear();
  impl_->track_latency.clear();
  impl_->plane_latency.clear();
  impl_->target_latency.clear();
  impl_->speed_latency.clear();
  impl_->compensation_latency.clear();
  impl_->codec_latency.clear();
  impl_->postprocess_latency.clear();
  impl_->fusion_latency.clear();
  impl_->dispatch_wait_latency.clear();
}

PerceptionProcessorStats PerceptionProcessor::stats() const
{
  std::lock_guard<std::mutex> lock(impl_->mutex);
  PerceptionProcessorStats out = impl_->stats;
  out.publish_ms_p50 = impl_->publish_latency.percentile(0.50);
  out.publish_ms_p95 = impl_->publish_latency.percentile(0.95);
  out.publish_ms_p99 = impl_->publish_latency.percentile(0.99);
  out.publish_ms_max = impl_->publish_latency.max();
  out.seg_ms_p50 = impl_->seg_latency.percentile(0.50);
  out.seg_ms_p95 = impl_->seg_latency.percentile(0.95);
  out.seg_ms_p99 = impl_->seg_latency.percentile(0.99);
  out.depth_ms_p50 = impl_->depth_latency.percentile(0.50);
  out.depth_ms_p95 = impl_->depth_latency.percentile(0.95);
  out.depth_ms_p99 = impl_->depth_latency.percentile(0.99);
  out.track_ms_p50 = impl_->track_latency.percentile(0.50);
  out.track_ms_p95 = impl_->track_latency.percentile(0.95);
  out.track_ms_p99 = impl_->track_latency.percentile(0.99);
  out.plane_ms_p50 = impl_->plane_latency.percentile(0.50);
  out.plane_ms_p95 = impl_->plane_latency.percentile(0.95);
  out.plane_ms_p99 = impl_->plane_latency.percentile(0.99);
  out.target_ms_p50 = impl_->target_latency.percentile(0.50);
  out.target_ms_p95 = impl_->target_latency.percentile(0.95);
  out.target_ms_p99 = impl_->target_latency.percentile(0.99);
  out.speed_ms_p50 = impl_->speed_latency.percentile(0.50);
  out.speed_ms_p95 = impl_->speed_latency.percentile(0.95);
  out.speed_ms_p99 = impl_->speed_latency.percentile(0.99);
  out.compensation_ms_p50 = impl_->compensation_latency.percentile(0.50);
  out.compensation_ms_p95 = impl_->compensation_latency.percentile(0.95);
  out.compensation_ms_p99 = impl_->compensation_latency.percentile(0.99);
  out.codec_ms_p50 = impl_->codec_latency.percentile(0.50);
  out.codec_ms_p95 = impl_->codec_latency.percentile(0.95);
  out.codec_ms_p99 = impl_->codec_latency.percentile(0.99);
  out.postprocess_ms_p50 = impl_->postprocess_latency.percentile(0.50);
  out.postprocess_ms_p95 = impl_->postprocess_latency.percentile(0.95);
  out.postprocess_ms_p99 = impl_->postprocess_latency.percentile(0.99);
  out.fusion_ms_p50 = impl_->fusion_latency.percentile(0.50);
  out.fusion_ms_p95 = impl_->fusion_latency.percentile(0.95);
  out.fusion_ms_p99 = impl_->fusion_latency.percentile(0.99);
  out.dispatch_wait_ms_p50 = impl_->dispatch_wait_latency.percentile(0.50);
  out.dispatch_wait_ms_p95 = impl_->dispatch_wait_latency.percentile(0.95);
  out.dispatch_wait_ms_p99 = impl_->dispatch_wait_latency.percentile(0.99);
  out.publish_ms_count = impl_->publish_latency.count();
  out.seg_ms_count = impl_->seg_latency.count();
  out.depth_ms_count = impl_->depth_latency.count();
  out.track_ms_count = impl_->track_latency.count();
  out.plane_ms_count = impl_->plane_latency.count();
  out.target_ms_count = impl_->target_latency.count();
  out.speed_ms_count = impl_->speed_latency.count();
  out.compensation_ms_count = impl_->compensation_latency.count();
  out.codec_ms_count = impl_->codec_latency.count();
  out.postprocess_ms_count = impl_->postprocess_latency.count();
  out.fusion_ms_count = impl_->fusion_latency.count();
  out.dispatch_wait_ms_count = impl_->dispatch_wait_latency.count();
  return out;
}

bool PerceptionProcessor::process(
  PerceptionFrameResult && frame, const PerceptionPoseInputs & poses,
  int64_t now_ns, PerceptionProcessorOutput & out)
{
  std::lock_guard<std::mutex> lock(impl_->mutex);
  PerceptionProcessorConfig & config = impl_->config;
  PerceptionProcessorStats & S = impl_->stats;
  out = PerceptionProcessorOutput{};
  S.frames_in++;
  const int64_t capture_ns = frame.capture_ts_mono_ns;
  if (capture_ns <= 0 || frame.frame_id == 0 || frame.meta.width == 0 ||
    frame.meta.height == 0)
  {
    S.frames_invalid++;
    out.error = "invalid perception frame";
    return false;
  }
  const int64_t ttl_ns = static_cast<int64_t>(config.compensation.ttl_ms * 1e6);
  const int64_t process_now_ns = now_ns > 0 ? now_ns : config.now_fn();
  if (ttl_ns > 0 && process_now_ns - capture_ns > ttl_ns) {
    S.frames_dropped_ttl++;
    out.error = "perception result expired (ttl)";
    return false;
  }
  const double capture_s = static_cast<double>(capture_ns) * 1e-9;
  if (frame.submit_ts_mono_ns > capture_ns) {
    impl_->dispatch_wait_latency.add(
      ms_between(capture_ns, frame.submit_ts_mono_ns));
  }
  const int meta_w = static_cast<int>(frame.meta.width);
  const int meta_h = static_cast<int>(frame.meta.height);
  const int grid_scale = std::max(1, config.grid_scale);
  const int grid_w = std::max(1, (meta_w + grid_scale / 2) / grid_scale);
  const int grid_h = std::max(1, (meta_h + grid_scale / 2) / grid_scale);

  // ---- seg decode + tracker --------------------------------------------
  int64_t t0 = config.now_fn();
  bool seg_ok = false;
  if (frame.seg_ok) {
    std::string seg_error;
    seg_ok = decode_seg_outputs(
      frame, impl_->seg_decoder, config, impl_->seg_detections, seg_error);
    if (!seg_ok) {
      S.seg_decode_failures++;
      impl_->seg_detections.clear();
    }
  } else {
    impl_->seg_detections.clear();
  }
  int64_t t1 = config.now_fn();
  const double seg_decode_ms = ms_between(t0, t1);
  impl_->seg_latency.add(seg_decode_ms);
  if (seg_ok) {
    S.seg_ok_frames++;
  } else {
    S.seg_failed_frames++;
  }
  std::vector<TrackerInput> tracker_inputs;
  tracker_inputs.reserve(impl_->seg_detections.size());
  if (seg_ok) {
    for (size_t i = 0; i < impl_->seg_detections.size(); ++i) {
      const SegDetection & det = impl_->seg_detections[i];
      if (!class_allowed(config.class_filter, det.cls)) {
        continue;
      }
      TrackerInput input;
      input.box[0] = det.x1;
      input.box[1] = det.y1;
      input.box[2] = det.x2;
      input.box[3] = det.y2;
      input.score = det.score;
      input.cls = det.cls;
      input.source_index = static_cast<int>(i);
      tracker_inputs.push_back(input);
    }
  }
  t0 = config.now_fn();
  const std::vector<TrackerOutput> track_outputs = seg_ok ?
    impl_->tracker.update(tracker_inputs, capture_s) :
    impl_->tracker.update({}, capture_s);
  t1 = config.now_fn();
  impl_->track_latency.add(ms_between(t0, t1));
  S.tracked_objects += track_outputs.size();

  // ---- depth decode + fusion grid --------------------------------------
  t0 = config.now_fn();
  bool depth_valid = false;
  DecodedDepth decoded_depth;
  std::vector<float> grid_depth;
  std::vector<uint16_t> publish_depth_mm;
  DepthValidity grid_validity;
  if (frame.depth_ok) {
    const uint32_t expected_w = frame.depth_transform.dst_width;
    const uint32_t expected_h = frame.depth_transform.dst_height;
    if (!decode_depth_output(frame.depth, expected_w, expected_h, decoded_depth)) {
      S.depth_decode_failures++;
    } else if (decoded_depth.validity.valid_ratio >= config.min_depth_valid_ratio) {
      downsample_depth_to_grid(
        decoded_depth, frame.meta.width, frame.meta.height, grid_w, grid_h,
        grid_depth, &grid_validity);
      if (grid_validity.valid &&
        grid_validity.valid_ratio >= config.min_depth_valid_ratio)
      {
        depth_valid = true;
      }
    }
  }
  if (depth_valid) {
    const uint32_t pw = std::min<uint32_t>(192, std::max<uint32_t>(1, config.depth_publish_width));
    const uint32_t ph = std::min<uint32_t>(108, std::max<uint32_t>(1, config.depth_publish_height));
    make_publish_depth_mm(grid_depth, grid_w, grid_h, pw, ph, publish_depth_mm);
  }
  t1 = config.now_fn();
  const double depth_decode_ms = ms_between(t0, t1);
  impl_->depth_latency.add(depth_decode_ms);
  if (!depth_valid) {
    if (!impl_->depth_missing_latched) {
      impl_->depth_missing_latched = true;
      impl_->clear_3d_and_velocities();
    }
    S.depth_missing_frames++;
    if (frame.depth_ok) {
      S.depth_invalid_frames++;
    }
  } else {
    S.depth_valid_frames++;
    if (impl_->depth_missing_latched) {
      impl_->depth_missing_latched = false;
      impl_->clear_3d_and_velocities();
      S.depth_recovery_resets++;
    }
  }

  std::string k_source;
  const PerceptionIntrinsics k_img = resolve_intrinsics(config, frame.meta, k_source);
  bool capture_pose_ok = rigid_is_valid(poses.map_from_base_capture) &&
    rigid_is_valid(poses.base_from_camera);
  RigidTransform map_from_camera_capture;
  if (capture_pose_ok) {
    map_from_camera_capture = rigid_compose(
      poses.map_from_base_capture, poses.base_from_camera);
    if (!rigid_is_valid(map_from_camera_capture)) {
      capture_pose_ok = false;
    }
  }
  const bool can_fuse_3d = depth_valid && k_img.valid && capture_pose_ok;
  PerceptionIntrinsics grid_k;
  if (k_img.valid) {
    grid_k.valid = true;
    grid_k.width = static_cast<uint32_t>(grid_w);
    grid_k.height = static_cast<uint32_t>(grid_h);
    grid_k.fx = k_img.fx * grid_w / meta_w;
    grid_k.fy = k_img.fy * grid_h / meta_h;
    grid_k.cx = k_img.cx * grid_w / meta_w;
    grid_k.cy = k_img.cy * grid_h / meta_h;
  }

  std::map<int, Target3D> current_targets;
  std::map<int, SpeedEst> speeds;
  PlaneEstimate plane;
  double plane_ms = 0.0;
  double target_ms = 0.0;
  double speed_ms = 0.0;
  if (can_fuse_3d) {
    GridFrame grid_frame;
    grid_frame.width = grid_w;
    grid_frame.height = grid_h;
    grid_frame.depth = grid_depth.data();
    grid_frame.intrinsics = grid_k;
    grid_frame.map_from_camera = map_from_camera_capture;
    std::vector<GridDetection> grid_dets;
    std::map<int, size_t> grid_by_track;
    for (const TrackerOutput & track : track_outputs) {
      if (track.state != TrackState::kActive || track.detection_index < 0 ||
        track.detection_index >= static_cast<int>(impl_->seg_detections.size()))
      {
        continue;
      }
      const SegDetection & det = impl_->seg_detections[track.detection_index];
      GridDetection gd = make_grid_detection(
        track, det, frame.seg_transform, grid_w, grid_h);
      grid_by_track[track.track_id] = grid_dets.size();
      grid_dets.push_back(std::move(gd));
    }
    std::vector<uint8_t> union_mask;
    build_dilated_union_mask(grid_dets, grid_w, grid_h, union_mask);
    t0 = config.now_fn();
    if (!grid_dets.empty()) {
      plane = estimate_road_plane(
        grid_frame, union_mask, impl_->rng, config.postprocess);
    }
    t1 = config.now_fn();
    plane_ms = ms_between(t0, t1);
    impl_->plane_latency.add(plane_ms);
    if (plane.valid) {
      S.plane_valid_frames++;
    }
    t0 = config.now_fn();
    for (const TrackerOutput & track : track_outputs) {
      const auto git = grid_by_track.find(track.track_id);
      if (git == grid_by_track.end()) {
        continue;
      }
      Target3D target = estimate_target_3d(
        grid_frame, grid_dets[git->second], plane, config.postprocess);
      current_targets[track.track_id] = target;
      auto & info = impl_->track_infos[track.track_id];
      info.has_3d = target.valid;
      if (target.valid) {
        info.target = target;
        info.last_obs_ts_s = capture_s;
        info.last_obs_ts_ns = capture_ns;
        info.last_range_m = std::sqrt(
          target.pos_camera.x * target.pos_camera.x +
          target.pos_camera.z * target.pos_camera.z);
        if (info.last_range_m <= config.postprocess.speed_max_range_m) {
          info.samples.push_back(
            TrackSample{
              capture_s, target.pos_map.x, target.pos_map.y, target.pos_map.z});
        }
        const double cutoff =
          capture_s - config.postprocess.speed_window_s - 0.05;
        size_t drop = 0;
        while (drop < info.samples.size() && info.samples[drop].t < cutoff) {
          ++drop;
        }
        if (drop > 0) {
          info.samples.erase(info.samples.begin(), info.samples.begin() + drop);
        }
      }
    }
    t1 = config.now_fn();
    target_ms = ms_between(t0, t1);
    impl_->target_latency.add(target_ms);
    t0 = config.now_fn();
    for (const TrackerOutput & track : track_outputs) {
      const auto info_it = impl_->track_infos.find(track.track_id);
      if (info_it == impl_->track_infos.end() || info_it->second.samples.empty()) {
        continue;
      }
      speeds[track.track_id] = estimate_theil_sen_speed(
        info_it->second.samples, capture_s, track.track_id, config.postprocess);
    }
    t1 = config.now_fn();
    speed_ms = ms_between(t0, t1);
    impl_->speed_latency.add(speed_ms);
  }
  if (frame.seg_ok || frame.depth_ok) {
    impl_->postprocess_latency.add(seg_decode_ms + depth_decode_ms);
  }
  if (can_fuse_3d) {
    impl_->fusion_latency.add(plane_ms + target_ms + speed_ms);
  }

  // ---- message assembly ------------------------------------------------
  const int64_t fusion_ts_ns = config.now_fn();
  const int64_t predict_ts_ns = config.now_fn();
  const int64_t t_comp0 = config.now_fn();
  const double depth_age_ms = ms_between(capture_ns, predict_ts_ns);
  PerceptionMessage msg;
  msg.frame_id = frame.frame_id;
  msg.capture_ts_ns = capture_ns;
  msg.fusion_ts_ns = fusion_ts_ns;
  msg.publish_ts_ns = predict_ts_ns;
  msg.seg_valid = seg_ok;
  msg.depth_valid = depth_valid;
  msg.depth_frame_id = depth_valid ? frame.frame_id : 0;
  msg.depth_age_ms = depth_age_ms;
  msg.seg.valid = seg_ok;
  msg.seg.input_width = frame.seg_transform.dst_width;
  msg.seg.input_height = frame.seg_transform.dst_height;
  msg.seg.mode = frame.seg_transform.mode == InputMode::kLetterbox ?
    "letterbox" : "stretch";
  msg.seg.image_width = frame.meta.width;
  msg.seg.image_height = frame.meta.height;
  msg.seg.resized_width = frame.seg_transform.resized_width;
  msg.seg.resized_height = frame.seg_transform.resized_height;
  msg.seg.pad_left = frame.seg_transform.pad_left;
  msg.seg.pad_top = frame.seg_transform.pad_top;
  msg.k.valid = k_img.valid;
  msg.k.intrinsics = k_img;
  msg.k.source = k_source;
  msg.k.calibration_version = !frame.meta.eis.calibration_version.empty() ?
    frame.meta.eis.calibration_version : frame.meta.calibration_version;
  msg.eis.valid = frame.meta.eis.valid;
  for (int i = 0; i < 9; ++i) {
    msg.eis.virtual_rotation[i] = frame.meta.eis.virtual_rotation[i];
  }
  if (frame.meta.eis.source_crop.width > 0) {
    msg.eis.crop_x = static_cast<int>(frame.meta.eis.source_crop.x);
    msg.eis.crop_y = static_cast<int>(frame.meta.eis.source_crop.y);
    msg.eis.crop_width = static_cast<int>(frame.meta.eis.source_crop.width);
    msg.eis.crop_height = static_cast<int>(frame.meta.eis.source_crop.height);
  } else {
    msg.eis.crop_x = static_cast<int>(frame.meta.crop.x);
    msg.eis.crop_y = static_cast<int>(frame.meta.crop.y);
    msg.eis.crop_width = static_cast<int>(frame.meta.crop.width);
    msg.eis.crop_height = static_cast<int>(frame.meta.crop.height);
  }
  msg.eis.calibration_version = frame.meta.eis.calibration_version.empty() ?
    frame.meta.calibration_version : frame.meta.eis.calibration_version;
  msg.eis.lookahead_frames = static_cast<int>(frame.meta.eis.lookahead_frames);
  msg.depth.valid = depth_valid;
  msg.depth.frame_id = msg.depth_frame_id;
  msg.depth.age_ms = depth_age_ms;
  msg.depth.input_width = frame.depth_transform.dst_width;
  msg.depth.input_height = frame.depth_transform.dst_height;
  msg.depth.mode = frame.depth_transform.mode == InputMode::kLetterbox ?
    "letterbox" : "stretch";
  if (depth_valid) {
    msg.depth.width = static_cast<uint16_t>(
      std::min<uint32_t>(192, std::max<uint32_t>(1, config.depth_publish_width)));
    msg.depth.height = static_cast<uint16_t>(
      std::min<uint32_t>(108, std::max<uint32_t>(1, config.depth_publish_height)));
    msg.depth.mm = publish_depth_mm;
  }
  if (can_fuse_3d && plane.valid) {
    msg.plane.valid = true;
    for (int i = 0; i < 3; ++i) {
      msg.plane.n[i] = plane.n[i];
    }
    msg.plane.d0 = plane.d0;
    msg.plane.camera_height_m = plane.d0;
    msg.plane.inlier_ratio = plane.inlier_ratio;
    msg.plane.residual_m = plane.residual;
    msg.plane.inliers = plane.inliers;
    msg.plane.candidates = plane.candidates;
    msg.plane.method = "ransac";
  }
  fill_ego(poses.map_from_base_capture, msg.ego_capture);
  fill_ego(poses.map_from_base_publish, msg.ego_publish);
  msg.base_from_camera_valid = rigid_is_valid(poses.base_from_camera);
  if (msg.base_from_camera_valid) {
    msg.base_from_camera_t = poses.base_from_camera.translation;
    msg.base_from_camera_q = poses.base_from_camera.rotation;
  }
  msg.policy = config.compensation;
  msg.velocity_window_s = config.postprocess.speed_window_s;

  std::vector<PerceptionObjectMessage> objects;
  objects.reserve(track_outputs.size());
  for (const TrackerOutput & track : track_outputs) {
    PerceptionObjectMessage obj;
    obj.track_id = track.track_id;
    obj.class_id = track.cls;
    obj.class_name = class_name(track.cls);
    obj.confidence = track.score;
    obj.state = track.state == TrackState::kActive ? "active" : "lost";
    obj.age_ms = track.age_s * 1000.0;
    obj.time_since_update_ms = track.time_since_update_s * 1000.0;
    obj.hits = track.hits;
    for (int i = 0; i < 4; ++i) {
      obj.box[i] = track.box[i];
    }
    const bool active = track.state == TrackState::kActive &&
      track.detection_index >= 0 &&
      track.detection_index < static_cast<int>(impl_->seg_detections.size());
    const SegDetection * det = active ?
      &impl_->seg_detections[track.detection_index] : nullptr;
    if (det && config.publish_masks && !det->mask.empty() && det->mask_w > 0 &&
      det->mask_h > 0)
    {
      obj.mask.present = true;
      if (det->mask_space == MaskSpace::kImage) {
        obj.mask.space = "image";
      } else if (det->mask_space == MaskSpace::kProto) {
        obj.mask.space = "proto";
      } else {
        obj.mask.space = "model";
      }
      obj.mask.x0 = det->mask_x0;
      obj.mask.y0 = det->mask_y0;
      obj.mask.w = det->mask_w;
      obj.mask.h = det->mask_h;
      obj.mask.data = det->mask;
    }
    const auto info_it = impl_->track_infos.find(track.track_id);
    const auto target_it = current_targets.find(track.track_id);
    Target3D tg;
    bool has_3d = false;
    bool within_range = false;
    bool has_target = false;
    const bool can_use_lost_target = !active &&
      info_it != impl_->track_infos.end() &&
      info_it->second.has_3d && depth_valid && k_img.valid && capture_pose_ok;
    if (active && target_it != current_targets.end()) {
      tg = target_it->second;
      has_target = true;
      if (tg.valid && can_fuse_3d) {
        has_3d = true;
        within_range = std::sqrt(
          tg.pos_camera.x * tg.pos_camera.x +
          tg.pos_camera.z * tg.pos_camera.z) <=
          config.postprocess.speed_max_range_m;
      }
    } else if (can_use_lost_target) {
      tg = info_it->second.target;
      has_3d = true;
      within_range = info_it->second.last_range_m <=
        config.postprocess.speed_max_range_m;
    }
    SpeedEst speed;
    const auto speed_it = speeds.find(track.track_id);
    if (speed_it != speeds.end()) {
      speed = speed_it->second;
    }
    if (speed.valid) {
      const double vmax = static_cast<double>(class_vmax_mps(track.cls));
      if (vmax > 0.0 && speed.speed_mps > vmax) {
        const double scale = vmax / speed.speed_mps;
        speed.v.x *= scale;
        speed.v.y *= scale;
        speed.v.z *= scale;
        speed.speed_mps = vmax;
        speed.speed_kmh = vmax * 3.6;
      }
    }
    std::string vel_state = "none";
    Vec3d vel_world;
    bool moving = false;
    const bool speed_valid = speed.valid && within_range;
    const bool preliminary = !speed_valid && within_range && speed.samples >= 3;
    if (has_3d) {
      if (active) {
        if (speed_valid) {
          vel_state = "valid";
        } else if (preliminary) {
          vel_state = "preliminary";
        }
      } else if (speed_valid || preliminary) {
        vel_state = "stale";
      }
      if (vel_state != "none") {
        vel_world = speed.v;
        moving = speed.speed_mps >= config.postprocess.moving_threshold_mps;
      }
    }
    double vel_sigma = 0.0;
    if (vel_state == "valid") {
      vel_sigma = std::max(speed.sigma_mps, config.valid_sigma_floor_mps);
    } else if (vel_state == "preliminary" || vel_state == "stale") {
      vel_sigma = std::max(speed.sigma_mps, config.preliminary_sigma_mps);
    }
    obj.vel_state = vel_state;
    obj.vel_world = vel_world;
    obj.vel_samples = speed.samples;
    obj.vel_coverage = speed.coverage;
    obj.vel_sigma_mps = vel_sigma;
    obj.speed_mps = vel_state != "none" ? speed.speed_mps : 0.0;
    obj.moving = moving;
    obj.moving_threshold_mps = config.postprocess.moving_threshold_mps;
    obj.vel_window_s = config.postprocess.speed_window_s;
    obj.v_max_prior_mps = class_vmax_mps(track.cls);
    obj.a_max_prior_mps2 = class_amax_mps2(track.cls);
    if (has_3d) {
      obj.has_3d = true;
      obj.mask_px = tg.mask_px;
      obj.r_class_used = tg.r_used;
      obj.z_depth_m = tg.z_e;
      obj.surface_method = surface_method_name(tg.method);
      obj.cut.left = tg.cut_left;
      obj.cut.right = tg.cut_right;
      obj.cut.bottom = tg.cut_bottom;
      obj.cut.mask_touch = tg.mask_touch;
      obj.pos_cam_capture = tg.pos_camera;
      obj.pos_map_capture = tg.pos_map;
      const int64_t last_obs_ns = active ? capture_ns :
        info_it->second.last_obs_ts_ns;
      obj.vel_last_update_ts_s = static_cast<double>(last_obs_ns) * 1e-9;
      obj.align_target_ts_s = static_cast<double>(last_obs_ns) * 1e-9;
      obj.pos_sigma_m = config.compensation.localization_sigma_m;
      obj.vel_age_ms = std::max(
        0.0,
        static_cast<double>(predict_ts_ns - last_obs_ns) * 1e-6);
      CompensationInput ci;
      ci.pos_map_capture = tg.pos_map;
      ci.capture_ts_s = capture_s;
      ci.vel_world = vel_world;
      ci.vel_sigma_mps = vel_sigma;
      ci.velocity_valid = vel_state == "valid" || vel_state == "stale";
      ci.velocity_preliminary = vel_state == "preliminary" ||
        (vel_state == "stale" && !speed_valid);
      ci.moving = moving;
      ci.last_observation_ts_s = active ? capture_s :
        info_it->second.last_obs_ts_s;
      ci.v_max_prior_mps = class_vmax_mps(track.cls);
      ci.a_max_prior_mps2 = class_amax_mps2(track.cls);
      ci.intrinsics = k_img;
      ci.map_from_base_publish = poses.map_from_base_publish;
      ci.base_from_camera = poses.base_from_camera;
      ci.has_pose = rigid_is_valid(poses.map_from_base_publish) &&
        rigid_is_valid(poses.base_from_camera);
      const CompensationResult cr = compensate_target(
        ci, config.compensation, predict_ts_ns);
      obj.comp_mode = cr.comp_mode;
      obj.pred_pos_map = cr.pred_pos_map;
      obj.pred_pos_base_link = cr.pred_pos_base_link;
      obj.pred_pixel[0] = cr.pred_pixel_x;
      obj.pred_pixel[1] = cr.pred_pixel_y;
      obj.pred_residual_sigma_m = cr.residual_sigma_m;
      obj.pred_residual_px = cr.residual_px;
      obj.decay_factor = cr.decay_factor;
      obj.pred_budget_ok = cr.budget_ok;
      obj.predict_valid_until_ts_s = cr.predict_valid_until_ts_s;
      obj.out_of_fov = cr.out_of_fov;
      const bool truncated = tg.cut_left || tg.cut_right || tg.cut_bottom ||
        tg.mask_touch;
      if (!active) {
        obj.gate = "hide";
        obj.omit_reason = "lost";
        obj.occluded = true;
        obj.live_draw = false;
      } else if (truncated) {
        obj.gate = "hide";
        obj.omit_reason = "truncated";
        obj.live_draw = false;
      } else if (cr.gate == std::string("hide")) {
        obj.gate = "hide";
        obj.omit_reason = cr.omit_reason[0] != '\0' ?
          std::string(cr.omit_reason) : std::string("residual");
        obj.live_draw = false;
      } else {
        obj.gate = cr.gate;
        obj.omit_reason = cr.omit_reason;
        obj.live_draw = cr.omit_reason[0] == '\0';
      }
    } else {
      obj.has_3d = false;
      obj.comp_mode = "none";
      obj.gate = "hide";
      obj.live_draw = false;
      if (!depth_valid) {
        obj.omit_reason = "depth_missing";
      } else if (!k_img.valid) {
        obj.omit_reason = "no_calibration";
      } else if (!capture_pose_ok) {
        obj.omit_reason = "no_pose";
      } else if (!active) {
        obj.omit_reason = "lost";
        obj.occluded = true;
      } else if (has_target && tg.mask_px < 5) {
        obj.omit_reason = "occluded";
        obj.occluded = true;
      } else {
        obj.omit_reason = "no_3d";
      }
    }
    if (obj.state == "active" && obj.occluded) {
      obj.state = "occluded";
    }
    objects.push_back(std::move(obj));
  }
  if (objects.size() > config.max_publish_objects) {
    std::stable_sort(
      objects.begin(), objects.end(),
      [](const PerceptionObjectMessage & a, const PerceptionObjectMessage & b) {
        if (a.confidence != b.confidence) {
          return a.confidence > b.confidence;
        }
        return a.track_id < b.track_id;
      });
    S.objects_truncated += objects.size() - config.max_publish_objects;
    objects.resize(config.max_publish_objects);
  }
  std::stable_sort(
    objects.begin(), objects.end(),
    [](const PerceptionObjectMessage & a, const PerceptionObjectMessage & b) {
      return a.track_id < b.track_id;
    });
  std::string frame_comp_mode = "none";
  for (const PerceptionObjectMessage & obj : objects) {
    if (obj.comp_mode == "ego_cv") {
      frame_comp_mode = "ego_cv";
    } else if (obj.comp_mode == "ego" && frame_comp_mode == "none") {
      frame_comp_mode = "ego";
    }
  }
  msg.comp_mode = frame_comp_mode;
  msg.objects = std::move(objects);
  const int64_t t_comp1 = config.now_fn();
  // Stamp the publish fields after compensation (the remaining codec work is
  // included conservatively in publish_ms but not in depth_age_ms).
  msg.publish_ts_ns = t_comp1;
  msg.depth_age_ms = ms_between(capture_ns, t_comp1);
  msg.depth.age_ms = msg.depth_age_ms;
  impl_->compensation_latency.add(ms_between(t_comp0, t_comp1));
  S.last_compensation_ms = ms_between(t_comp0, t_comp1);

  for (const PerceptionObjectMessage & obj : msg.objects) {
    if (obj.state == "active") {
      S.active_objects++;
    } else {
      S.lost_objects++;
    }
    if (obj.has_3d) {
      S.objects_with_3d++;
    }
    if (obj.comp_mode != "none") {
      S.objects_compensated++;
    }
    if (obj.comp_mode == "ego_cv") {
      S.objects_predicted++;
    }
    if (obj.live_draw) {
      S.objects_live_draw++;
    }
    if (!obj.omit_reason.empty()) {
      S.objects_omitted++;
    }
  }

  const int64_t t_codec0 = config.now_fn();
  PerceptionSerializationResult serialized;
  serialize_perception_message(msg, config.serialize_limits, serialized);
  const int64_t t_codec1 = config.now_fn();
  impl_->codec_latency.add(ms_between(t_codec0, t_codec1));
  if (!serialized.ok) {
    S.serialization_errors++;
    out.error = serialized.error;
    return false;
  }
  out.published = true;
  out.message = std::move(serialized.bytes);
  out.frame_id = msg.frame_id;
  out.object_count = msg.objects.size();
  out.depth_valid = depth_valid;
  out.comp_mode = msg.comp_mode;
  out.publish_ts_ns = t_codec1;
  out.serialization = std::move(serialized);
  if (out.serialization.degraded) {
    S.messages_degraded++;
  }
  if (out.serialization.masks_dropped) {
    S.messages_masks_dropped++;
  }
  if (out.serialization.objects_dropped) {
    S.messages_objects_dropped++;
  }
  if (out.serialization.depth_downsampled) {
    S.messages_depth_downsampled++;
  }
  S.masks_dropped_total += out.serialization.masks_dropped_count;
  S.objects_dropped_total += out.serialization.objects_dropped_count;
  S.frames_published++;
  S.last_message_bytes = out.message.size();
  S.last_frame_id = msg.frame_id;
  S.last_publish_ts_mono_ns = t_codec1;
  S.total_bytes += out.message.size();
  S.max_message_bytes = std::max<uint64_t>(
    S.max_message_bytes, static_cast<uint64_t>(out.message.size()));
  S.last_depth_age_ms = msg.depth_age_ms;
  S.last_depth_valid = depth_valid;
  S.last_depth_frame_id = msg.depth_frame_id;
  S.last_comp_mode = msg.comp_mode;
  impl_->publish_latency.add(ms_between(capture_ns, t_codec1));
  return true;
}  // NOLINT(readability/fn_size)
}  // namespace robot_webrtc::av
