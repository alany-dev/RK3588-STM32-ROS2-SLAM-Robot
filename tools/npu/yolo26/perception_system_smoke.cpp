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
// Board-side smoke/benchmark for the ticket-20 fused perception pipeline:
// PerceptionStage (ticket 19) -> PerceptionProcessor (seg decode / ByteTrack /
// depth decode / 3D postprocess / compensation / av-perception codec).
// Runs the real RKNN/RGA backend of robot_webrtc::av::PerceptionStage over a
// synthetic 1536x864 NV12 frame source at 30 fps, without ROS, and prints the
// same stage statistics the AV node publishes under perception.* diagnostics.
//
// Build on the board (from the synced workspace containing app/src/robot_webrtc):
//   g++ -O2 -std=c++17 -march=armv8.2-a+fp16 \
//     -Iapp/src/robot_webrtc/include -Igen -I/home/cat/.local/include -I/usr/include/rga \
//     tools/npu/yolo26/perception_system_smoke.cpp \
//     app/src/robot_webrtc/src/av/perception/*.cpp \
//     app/src/robot_webrtc/src/av/frame/{frame_pool,frame_meta,dma_buffer}.cpp \
//     app/src/robot_webrtc/src/av/encode/{encode_stage,encoded_frame_queue,mpp_video_encoder}.cpp \
//     app/src/robot_webrtc/src/common/json/json_object.cpp \
//     app/src/robot_webrtc/src/common/metrics/latency_stats.cpp \
//     app/src/robot_webrtc/src/common/time/clock.cpp \
//     -L/home/cat/.local/lib -Wl,-rpath,/home/cat/.local/lib \
//     -lrknnrt -lrga -lrockchip_mpp -lpthread -o perception_system_smoke
// (gen/robot_webrtc/features.hpp must define ROBOT_WEBRTC_HAVE_RKNN 1,
//  ROBOT_WEBRTC_HAVE_RGA 1 and ROBOT_WEBRTC_HAVE_MPP 1).
//
// Options:
//   --seconds N --writer-hz 30 --target-fps 10 --workers/cores/dup
//   --encode-mode off|baseline|concurrent  (same 30 fps frame stream feeds MPP
//       EncodeStage; baseline runs encode only, concurrent runs both branches)
//   --width W --height H --fx/fy/cx/cy     synthetic frame geometry/intrinsics
//   --eis-meta 0|1                         bypass vs valid K_stab/EIS metadata
//   --sof-offset-ms X                      backdate capture_ts_mono_ns (synthetic
//       SOF) by X ms, e.g. the measured 16.4 ms V4L2 SOF->DQ latency, so the
//       processor publish_ms measures SOF->publish rather than offer->publish
//   --nv12-file FILE                       raw NV12 frame (stride=width, aligned
//       height, frame_bytes = stride*aligned_h*3/2) repeated as the synthetic source
#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iterator>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "robot_webrtc/av/encode/encode_stage.hpp"
#include "robot_webrtc/av/encode/video_encoder.hpp"
#include "robot_webrtc/av/frame/dma_buffer.hpp"
#include "robot_webrtc/av/frame/frame_pool.hpp"
#include "robot_webrtc/av/perception/perception_processor.hpp"
#include "robot_webrtc/av/perception/perception_stage.hpp"

namespace
{
using robot_webrtc::av::DmaHeapBuffer;
using robot_webrtc::av::EncodeOutput;
using robot_webrtc::av::EncodeStage;
using robot_webrtc::av::EncodeStageConfig;
using robot_webrtc::av::FrameLease;
using robot_webrtc::av::FrameMeta;
using robot_webrtc::av::FramePool;
using robot_webrtc::av::FramePriority;
using robot_webrtc::av::PerceptionFrameResult;
using robot_webrtc::av::PerceptionStage;
using robot_webrtc::av::PerceptionStageConfig;
using robot_webrtc::av::PerceptionStageStats;
using robot_webrtc::av::RawModelOutput;
using robot_webrtc::av::RawTensor;
using robot_webrtc::av::VideoAccessUnitPtr;
using robot_webrtc::av::VideoEncoderConfig;
using robot_webrtc::common::monotonic_now_ns;

struct Args
{
  std::string seg_model = "/home/cat/work/npu-bench/models/yolo26n-seg-rk3588.rknn";
  std::string depth_model =
    "/home/cat/work/npu-bench/t19-depth/models/n_depth_640x480_stretch_int8_c32_nyu.rknn";
  std::string seg_cores = "auto,auto";
  std::string depth_cores = "auto,auto";
  std::string worker_cpus = "4,5,6,7";
  std::string control_cpus = "5";
  std::string encode_mode = "off";
  std::string json;
  std::string nv12_file;
  int width = 1536;
  int height = 864;
  double fx = 1200.0;
  double fy = 1200.0;
  double cx = 768.0;
  double cy = 432.0;
  int eis_meta = 0;
  double sof_offset_ms = 0.0;
  int publish_masks = 1;
  int max_objects = 64;
  int seg_workers = 2;
  int depth_workers = 2;
  int target_fps = 10;
  int seconds = 5;
  int max_rga = 2;
  int adaptive = 0;
  int dup = 0;
  int writer_hz = 30;
  int seg_input_w = 640;
  int seg_input_h = 640;
  int depth_input_w = 640;
  int depth_input_h = 480;
};

void parse_dims(const std::string & value, int & width, int & height)
{
  const size_t x = value.find('x');
  if (x == std::string::npos) {
    std::fprintf(stderr, "bad WxH value: %s\n", value.c_str());
    std::exit(2);
  }
  width = std::atoi(value.substr(0, x).c_str());
  height = std::atoi(value.substr(x + 1).c_str());
}

Args parse_args(int argc, char ** argv)
{
  Args args;
  for (int i = 1; i < argc; ++i) {
    const std::string key = argv[i];
    if (i + 1 >= argc) {
      std::fprintf(stderr, "missing value for %s\n", key.c_str());
      std::exit(2);
    }
    const std::string value = argv[++i];
    if (key == "--seg-model") {args.seg_model = value;}
    else if (key == "--depth-model") {args.depth_model = value;}
    else if (key == "--seg-cores") {args.seg_cores = value;}
    else if (key == "--depth-cores") {args.depth_cores = value;}
    else if (key == "--seg-workers") {args.seg_workers = std::atoi(value.c_str());}
    else if (key == "--depth-workers") {args.depth_workers = std::atoi(value.c_str());}
    else if (key == "--target-fps") {args.target_fps = std::atoi(value.c_str());}
    else if (key == "--seconds") {args.seconds = std::atoi(value.c_str());}
    else if (key == "--max-rga") {args.max_rga = std::atoi(value.c_str());}
    else if (key == "--adaptive") {args.adaptive = std::atoi(value.c_str());}
    else if (key == "--dup") {args.dup = std::atoi(value.c_str());}
    else if (key == "--worker-cpus") {args.worker_cpus = value;}
    else if (key == "--control-cpus") {args.control_cpus = value;}
    else if (key == "--encode-mode") {args.encode_mode = value;}
    else if (key == "--json") {args.json = value;}
    else if (key == "--nv12-file") {args.nv12_file = value;}
    else if (key == "--width") {args.width = std::atoi(value.c_str());}
    else if (key == "--height") {args.height = std::atoi(value.c_str());}
    else if (key == "--fx") {args.fx = std::atof(value.c_str());}
    else if (key == "--fy") {args.fy = std::atof(value.c_str());}
    else if (key == "--cx") {args.cx = std::atof(value.c_str());}
    else if (key == "--cy") {args.cy = std::atof(value.c_str());}
    else if (key == "--eis-meta") {args.eis_meta = std::atoi(value.c_str());}
    else if (key == "--sof-offset-ms") {args.sof_offset_ms = std::atof(value.c_str());}
    else if (key == "--publish-masks") {args.publish_masks = std::atoi(value.c_str());}
    else if (key == "--max-objects") {args.max_objects = std::atoi(value.c_str());}
    else if (key == "--seg-input") {parse_dims(value, args.seg_input_w, args.seg_input_h);}
    else if (key == "--depth-input") {parse_dims(value, args.depth_input_w, args.depth_input_h);}
    else {
      std::fprintf(stderr, "unknown argument %s\n", key.c_str());
      std::exit(2);
    }
  }
  if (args.encode_mode != "off" && args.encode_mode != "baseline" &&
    args.encode_mode != "concurrent")
  {
    std::fprintf(stderr, "bad --encode-mode: %s\n", args.encode_mode.c_str());
    std::exit(2);
  }
  if (args.width <= 0 || args.height <= 0) {
    std::fprintf(stderr, "bad --width/--height\n");
    std::exit(2);
  }
  return args;
}

std::string tensor_summary(const RawModelOutput & output)
{
  std::string text;
  for (const RawTensor & tensor : output.tensors) {
    if (!text.empty()) {
      text += "; ";
    }
    text += tensor.name + " dims=[";
    for (size_t i = 0; i < tensor.dims.size(); ++i) {
      if (i > 0) {
        text += ",";
      }
      text += std::to_string(tensor.dims[i]);
    }
    text += "] type=" + std::string(robot_webrtc::av::tensor_dtype_name(tensor.dtype)) +
      " bytes=" + std::to_string(tensor.bytes.size()) +
      " scale=" + std::to_string(tensor.scale) +
      " zp=" + std::to_string(tensor.zero_point);
  }
  return text;
}
}  // namespace

int main(int argc, char ** argv)
{
  const Args args = parse_args(argc, argv);
  const bool perception_enabled = args.encode_mode != "baseline";
  const bool encode_enabled = args.encode_mode != "off";
  PerceptionStageConfig config;
  config.enabled = true;
  config.seg_model_path = args.seg_model;
  config.depth_model_path = args.depth_model;
  config.seg_input_width = static_cast<uint32_t>(args.seg_input_w);
  config.seg_input_height = static_cast<uint32_t>(args.seg_input_h);
  config.depth_input_width = static_cast<uint32_t>(args.depth_input_w);
  config.depth_input_height = static_cast<uint32_t>(args.depth_input_h);
  config.seg_cores = args.seg_cores;
  config.depth_cores = args.depth_cores;
  config.seg_workers = static_cast<size_t>(args.seg_workers);
  config.depth_workers = static_cast<size_t>(args.depth_workers);
  config.dup_context = args.dup != 0;
  if (!args.worker_cpus.empty() || !args.control_cpus.empty()) {
    std::string cpu_error;
    if (!robot_webrtc::av::parse_cpu_list(
        args.worker_cpus, config.worker_cpus, cpu_error) ||
      !robot_webrtc::av::parse_cpu_list(
        args.control_cpus, config.control_cpus, cpu_error))
    {
      std::fprintf(stderr, "bad cpu affinity: %s\n", cpu_error.c_str());
      return 2;
    }
  }
  config.adaptive_enabled = args.adaptive != 0;
  config.ladder.target_fps = static_cast<uint32_t>(args.target_fps);
  config.ladder.input_fps = static_cast<uint32_t>(args.writer_hz);
  config.ladder.min_fps = std::min<uint32_t>(5u, config.ladder.target_fps);
  config.max_rga_concurrency = static_cast<size_t>(args.max_rga);

  robot_webrtc::av::PerceptionProcessorConfig processor_config;
  processor_config.fallback_fx = args.fx;
  processor_config.fallback_fy = args.fy;
  processor_config.fallback_cx = args.cx;
  processor_config.fallback_cy = args.cy;
  processor_config.publish_masks = args.publish_masks != 0;
  processor_config.max_publish_objects = static_cast<size_t>(std::max(0, args.max_objects));
  robot_webrtc::av::PerceptionProcessor processor(processor_config);
  robot_webrtc::av::PerceptionPoseInputs poses;
  poses.map_from_base_capture.valid = true;
  poses.base_from_camera.valid = true;
  poses.map_from_base_publish.valid = true;

  std::mutex result_mutex;
  int results = 0;
  int seg_ok = 0;
  int depth_ok = 0;
  int seg_stale = 0;
  std::string seg_contract;
  std::string depth_contract;
  std::string first_seg_error;
  std::string first_depth_error;
  std::unique_ptr<PerceptionStage> stage;
  if (perception_enabled) {
    stage = std::make_unique<PerceptionStage>(config);
    stage->set_result_sink(
    [&](PerceptionFrameResult && result, int64_t now_ns) {
      {
        std::lock_guard<std::mutex> lock(result_mutex);
        results++;
        if (result.seg_ok) {seg_ok++;}
        if (result.depth_valid) {depth_ok++;}
        if (first_seg_error.empty() && !result.seg_error.empty()) {
          first_seg_error = result.seg_error;
        }
        if (first_depth_error.empty() && !result.depth_error.empty()) {
          first_depth_error = result.depth_error;
        }
        if (seg_contract.empty() && result.seg_ok) {
          seg_contract = tensor_summary(result.seg);
        }
        if (depth_contract.empty() && result.depth_ok) {
          depth_contract = tensor_summary(result.depth);
        }
      }
      robot_webrtc::av::PerceptionProcessorOutput out;
      (void)processor.process(std::move(result), poses, now_ns, out);
      });
    std::string error;
    if (!stage->start(error)) {
      std::fprintf(stderr, "perception start failed: %s\n", error.c_str());
      return 1;
    }
  }

  std::unique_ptr<EncodeStage> encode_stage;
  EncodeOutput encode_output;
  if (encode_enabled) {
    std::string encode_error;
    std::unique_ptr<robot_webrtc::av::VideoEncoder> encoder =
      robot_webrtc::av::make_h264_video_encoder(encode_error);
    if (!encoder) {
      std::fprintf(stderr, "video encoder unavailable: %s\n", encode_error.c_str());
      return 1;
    }
    VideoEncoderConfig video_config;
    video_config.fps = args.writer_hz;
    video_config.bitrate_bps = 4'000'000;
    video_config.gop_frames = 0;
    EncodeStageConfig encode_config;
    encode_config.encoder = video_config;
    encode_config.max_pending_frames = 2;
    encode_config.max_queue_bytes = 4 * 1024 * 1024;
    encode_stage = std::make_unique<EncodeStage>(
      encode_config, std::move(encoder), &robot_webrtc::common::monotonic_now_ns);
    if (!encode_stage->start(encode_error)) {
      std::fprintf(stderr, "encode start failed: %s\n", encode_error.c_str());
      return 1;
    }
    encode_output = encode_stage->addOutput("viewer", encode_config.max_queue_bytes);
  }

  const uint32_t width = static_cast<uint32_t>(args.width);
  const uint32_t height = static_cast<uint32_t>(args.height);
  const uint32_t stride = width;
  const uint32_t aligned_height = (height + 15u) & ~15u;
  const size_t uv_offset = static_cast<size_t>(stride) * aligned_height;
  const size_t frame_bytes = uv_offset * 3 / 2;
  const size_t pool_capacity = encode_enabled ? 16 : 8;
  FramePool pool(pool_capacity, "smoke", 500'000'000);
  std::vector<DmaHeapBuffer> dma_buffers(pool_capacity);
  std::vector<std::vector<uint8_t>> buffers(pool_capacity);
  std::vector<uint8_t> nv12_frame;
  if (!args.nv12_file.empty()) {
    std::ifstream in(args.nv12_file, std::ios::binary);
    nv12_frame.assign(
      std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>());
    if (nv12_frame.size() != frame_bytes) {
      std::fprintf(
        stderr, "nv12 file %s has %zu bytes, expected %zu\n",
        args.nv12_file.c_str(), nv12_frame.size(), frame_bytes);
      return 2;
    }
  }
  int dma_frames = 0;
  for (size_t i = 0; i < pool_capacity; ++i) {
    std::string dma_error;
    int fd = -1;
    uint8_t * data = nullptr;
    if (dma_buffers[i].allocate("/dev/dma_heap/cma", frame_bytes, dma_error) &&
      dma_buffers[i].valid())
    {
      fd = dma_buffers[i].fd();
      data = static_cast<uint8_t *>(dma_buffers[i].data());
      dma_frames++;
    } else {
      buffers[i].assign(frame_bytes, 0x80);
      data = buffers[i].data();
    }
    if (!nv12_frame.empty()) {
      std::memcpy(data, nv12_frame.data(), frame_bytes);
    } else if (fd >= 0) {
      std::memset(data, 0x80, frame_bytes);
    }
    pool.set_buffer(static_cast<uint32_t>(i), fd, data, frame_bytes);
  }

  const int64_t start_ns = monotonic_now_ns();
  const int64_t duration_ns = static_cast<int64_t>(args.seconds) * 1'000'000'000LL;
  const int64_t period_ns = 1'000'000'000LL / std::max(1, args.writer_hz);
  int64_t next_ns = start_ns + period_ns;
  uint64_t frame_id = 0;
  uint64_t frames_generated = 0;
  uint64_t encode_offered = 0;
  uint64_t encode_popped = 0;
  uint64_t encode_keyframes = 0;
  uint64_t encode_bytes = 0;
  int acquire_failures = 0;
  auto drain_encode_queue = [&]() {
      for (;; ) {
        VideoAccessUnitPtr unit = encode_output.queue->pop();
        if (!unit) {
          break;
        }
        encode_popped++;
        encode_bytes += unit->size_bytes();
        if (unit->keyframe) {
          encode_keyframes++;
        }
      }
    };
  while (monotonic_now_ns() - start_ns < duration_ns) {
    const int64_t now_ns = monotonic_now_ns();
    if (now_ns < next_ns) {
      std::this_thread::sleep_for(std::chrono::nanoseconds(next_ns - now_ns));
    }
    const int64_t offer_ns = monotonic_now_ns();
    const int64_t capture_ns = offer_ns -
      static_cast<int64_t>(args.sof_offset_ms * 1e6);
    frames_generated++;
    FrameMeta meta;
    meta.frame_id = ++frame_id;
    meta.sequence = frame_id;
    meta.capture_ts_mono_ns = capture_ns;
    meta.ros_stamp_ns = capture_ns;
    meta.width = width;
    meta.height = height;
    meta.stride = stride;
    meta.aligned_height = aligned_height;
    meta.buffer_bytes = frame_bytes;
    meta.uv_offset = uv_offset;
    meta.crop.x = 0;
    meta.crop.y = 0;
    meta.crop.width = width;
    meta.crop.height = height;
    meta.ros_frame_id = "smoke";
    meta.camera_model = "synthetic";
    meta.calibration_version = "smoke";
    if (args.eis_meta != 0) {
      meta.eis.valid = true;
      meta.eis.calibration_version = "smoke-eis";
      meta.eis.lookahead_frames = 0;
      const float ks[9] = {
        static_cast<float>(args.fx), 0.0f, static_cast<float>(args.cx),
        0.0f, static_cast<float>(args.fy), static_cast<float>(args.cy),
        0.0f, 0.0f, 1.0f};
      std::memcpy(meta.eis.k_stab, ks, sizeof(ks));
      for (int i = 0; i < 9; ++i) {
        meta.eis.virtual_rotation[i] = (i % 4 == 0) ? 1.0f : 0.0f;
      }
      meta.eis.source_crop.x = width < 1920u ? (1920u - width) / 2u : 0u;
      meta.eis.source_crop.y = height < 1080u ? (1080u - height) / 2u : 0u;
      meta.eis.source_crop.width = width;
      meta.eis.source_crop.height = height;
    }
    FrameLease lease = pool.acquire(meta, "smoke", offer_ns, FramePriority::kHigh);
    if (!lease.valid()) {
      acquire_failures++;
      next_ns += period_ns;
      continue;
    }
    if (encode_enabled) {
      encode_stage->offer(lease, offer_ns);
      encode_offered++;
    }
    if (perception_enabled) {
      stage->offer(lease, offer_ns);
    }
    if (encode_enabled) {
      drain_encode_queue();
    }
    next_ns += period_ns;
  }

  // Drain both branches (bounded by join timeout + model latency).
  const int64_t drain_deadline = monotonic_now_ns() + 3'000'000'000LL;
  while (monotonic_now_ns() < drain_deadline) {
    bool done = true;
    if (perception_enabled) {
      const PerceptionStageStats stats = stage->stats();
      if (!(stats.in_flight == 0 && stats.frames_joined >= stats.frames_dispatched &&
        stats.frames_published + stats.stale_results >= stats.frames_joined))
      {
        done = false;
      }
    }
    if (encode_enabled) {
      drain_encode_queue();
      const robot_webrtc::av::EncodeStageStats estats = encode_stage->stats();
      if (!(estats.frames_encoded >= encode_offered &&
        encode_popped >= encode_offered))
      {
        done = false;
      }
    }
    if (done && pool.stats().slots_leased == 0) {
      break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  PerceptionStageStats stats{};
  robot_webrtc::av::PerceptionProcessorStats pstats{};
  if (perception_enabled) {
    stage->stop();
    stats = stage->stats();
    pstats = processor.stats();
  }
  robot_webrtc::av::EncodeStageStats enc_stats{};
  if (encode_enabled) {
    drain_encode_queue();
    enc_stats = encode_stage->stats();
    encode_stage->stop();
  }
  if (!args.json.empty() && std::freopen(args.json.c_str(), "w", stdout) == nullptr) {
    std::fprintf(stderr, "cannot open json output: %s\n", args.json.c_str());
    return 1;
  }

  std::printf(
    "{\"seg_model\":\"%s\",\"depth_model\":\"%s\",\"seg_input\":\"%dx%d\",\"depth_input\":\"%dx%d\","
    "\"seg_cores\":\"%s\",\"depth_cores\":\"%s\",\"seg_workers\":%d,\"depth_workers\":%d,"
    "\"target_fps\":%d,\"adaptive\":%d,\"max_rga\":%d,\"dup\":%d,"
    "\"width\":%d,\"height\":%d,\"eis_meta\":%d,\"sof_offset_ms\":%.2f,\"encode_mode\":\"%s\","
    "\"frames_generated\":%llu,\"dma_frames\":%d,"
    "\"frames_offered\":%llu,\"frames_dispatched\":%llu,\"frames_joined\":%llu,"
    "\"frames_published\":%llu,\"seg_ok\":%d,\"depth_ok\":%d,\"acquire_failures\":%d,"
    "\"stride_skipped\":%llu,\"window_full_drops\":%llu,\"ring_full_drops\":%llu,"
    "\"join_timeouts\":%llu,\"stale_results\":%llu,\"seg_failed\":%llu,\"depth_failed\":%llu,"
    "\"inbox_replaced\":%llu,\"ring_peak_in_use\":%u,\"in_flight_peak\":%u,"
    "\"degrade_level\":%llu,\"degrade_escalations\":%llu,\"active_stride\":%u,"
    "\"system_ms_p50\":%.3f,\"system_ms_p95\":%.3f,\"system_ms_p99\":%.3f,\"system_ms_max\":%.3f,"
    "\"join_ms_p50\":%.3f,\"join_ms_p95\":%.3f,\"join_ms_max\":%.3f,"
    "\"model_max_ms_p50\":%.3f,\"model_max_ms_p95\":%.3f,\"model_max_ms_p99\":%.3f,\"model_max_ms_max\":%.3f,"
    "\"seg_prepare_ms_p50\":%.3f,\"seg_prepare_ms_p95\":%.3f,"
    "\"depth_prepare_ms_p50\":%.3f,\"depth_prepare_ms_p95\":%.3f,"
    "\"seg_run_ms_p50\":%.3f,\"seg_run_ms_p95\":%.3f,\"seg_run_ms_max\":%.3f,"
    "\"depth_run_ms_p50\":%.3f,\"depth_run_ms_p95\":%.3f,\"depth_run_ms_max\":%.3f,"
    "\"seg_contract\":\"%s\",\"depth_contract\":\"%s\","
    "\"seg_error\":\"%s\",\"depth_error\":\"%s\","
    "\"nv12_file\":\"%s\",\"publish_masks\":%d,\"max_objects\":%d,"
    "\"processor_frames_published\":%llu,\"processor_depth_valid_frames\":%llu,"
    "\"processor_depth_missing_frames\":%llu,\"processor_depth_recovery_resets\":%llu,"
    "\"processor_seg_decode_failures\":%llu,\"processor_depth_decode_failures\":%llu,"
    "\"processor_active_objects\":%llu,\"processor_lost_objects\":%llu,"
    "\"processor_objects_with_3d\":%llu,\"processor_objects_compensated\":%llu,"
    "\"processor_objects_predicted\":%llu,\"processor_objects_live_draw\":%llu,"
    "\"processor_messages_degraded\":%llu,\"processor_messages_masks_dropped\":%llu,"
    "\"processor_messages_objects_dropped\":%llu,\"processor_messages_depth_downsampled\":%llu,"
    "\"processor_last_bytes\":%llu,\"processor_max_bytes\":%llu,"
    "\"publish_ms_p50\":%.3f,\"publish_ms_p95\":%.3f,\"publish_ms_p99\":%.3f,\"publish_ms_max\":%.3f,"
    "\"seg_ms_p50\":%.3f,\"seg_ms_p95\":%.3f,\"depth_ms_p50\":%.3f,\"depth_ms_p95\":%.3f,"
    "\"track_ms_p50\":%.3f,\"track_ms_p95\":%.3f,\"plane_ms_p50\":%.3f,\"plane_ms_p95\":%.3f,"
    "\"target_ms_p50\":%.3f,\"target_ms_p95\":%.3f,\"speed_ms_p50\":%.3f,\"speed_ms_p95\":%.3f,"
    "\"compensation_ms_p50\":%.3f,\"compensation_ms_p95\":%.3f,"
    "\"codec_ms_p50\":%.3f,\"codec_ms_p95\":%.3f,\"last_comp_mode\":\"%s\","
    "\"encode_offered\":%llu,\"encode_encoded\":%llu,\"encode_popped\":%llu,"
    "\"encode_dropped_input\":%llu,\"encode_put_failures\":%llu,"
    "\"encode_access_units\":%llu,\"encode_keyframes\":%llu,\"encode_bytes\":%llu,"
    "\"encode_latency_ms_p50\":%.3f,\"encode_latency_ms_p95\":%.3f,"
    "\"encode_latency_ms_max\":%.3f,\"encode_in_flight\":%llu,"
    "\"encode_scale_failures\":%llu}",
    args.seg_model.c_str(), args.depth_model.c_str(),
    args.seg_input_w, args.seg_input_h, args.depth_input_w, args.depth_input_h,
    args.seg_cores.c_str(), args.depth_cores.c_str(), args.seg_workers, args.depth_workers,
    args.target_fps, args.adaptive, args.max_rga, args.dup,
    args.width, args.height, args.eis_meta, args.sof_offset_ms, args.encode_mode.c_str(),
    static_cast<unsigned long long>(frames_generated), dma_frames,
    static_cast<unsigned long long>(stats.frames_offered),
    static_cast<unsigned long long>(stats.frames_dispatched),
    static_cast<unsigned long long>(stats.frames_joined),
    static_cast<unsigned long long>(stats.frames_published),
    seg_ok, depth_ok, acquire_failures,
    static_cast<unsigned long long>(stats.stride_skipped),
    static_cast<unsigned long long>(stats.window_full_drops),
    static_cast<unsigned long long>(stats.ring_full_drops),
    static_cast<unsigned long long>(stats.join_timeouts),
    static_cast<unsigned long long>(stats.stale_results),
    static_cast<unsigned long long>(stats.seg_failed),
    static_cast<unsigned long long>(stats.depth_failed),
    static_cast<unsigned long long>(stats.inbox_replaced),
    stats.ring_peak_in_use, stats.in_flight_peak,
    static_cast<unsigned long long>(stats.degrade_level),
    static_cast<unsigned long long>(stats.degrade_escalations),
    stats.active_stride,
    stats.system_ms_p50, stats.system_ms_p95, stats.system_ms_p99, stats.system_ms_max,
    stats.join_ms_p50, stats.join_ms_p95, stats.join_ms_max,
    stats.model_max_ms_p50, stats.model_max_ms_p95, stats.model_max_ms_p99,
    stats.model_max_ms_max,
    stats.seg_prepare_ms_p50, stats.seg_prepare_ms_p95,
    stats.depth_prepare_ms_p50, stats.depth_prepare_ms_p95,
    stats.seg_run_ms_p50, stats.seg_run_ms_p95, stats.seg_run_ms_max,
    stats.depth_run_ms_p50, stats.depth_run_ms_p95, stats.depth_run_ms_max,
    seg_contract.c_str(), depth_contract.c_str(),
    first_seg_error.c_str(), first_depth_error.c_str(),
    args.nv12_file.c_str(), args.publish_masks, args.max_objects,
    static_cast<unsigned long long>(pstats.frames_published),
    static_cast<unsigned long long>(pstats.depth_valid_frames),
    static_cast<unsigned long long>(pstats.depth_missing_frames),
    static_cast<unsigned long long>(pstats.depth_recovery_resets),
    static_cast<unsigned long long>(pstats.seg_decode_failures),
    static_cast<unsigned long long>(pstats.depth_decode_failures),
    static_cast<unsigned long long>(pstats.active_objects),
    static_cast<unsigned long long>(pstats.lost_objects),
    static_cast<unsigned long long>(pstats.objects_with_3d),
    static_cast<unsigned long long>(pstats.objects_compensated),
    static_cast<unsigned long long>(pstats.objects_predicted),
    static_cast<unsigned long long>(pstats.objects_live_draw),
    static_cast<unsigned long long>(pstats.messages_degraded),
    static_cast<unsigned long long>(pstats.messages_masks_dropped),
    static_cast<unsigned long long>(pstats.messages_objects_dropped),
    static_cast<unsigned long long>(pstats.messages_depth_downsampled),
    static_cast<unsigned long long>(pstats.last_message_bytes),
    static_cast<unsigned long long>(pstats.max_message_bytes),
    pstats.publish_ms_p50, pstats.publish_ms_p95, pstats.publish_ms_p99, pstats.publish_ms_max,
    pstats.seg_ms_p50, pstats.seg_ms_p95, pstats.depth_ms_p50, pstats.depth_ms_p95,
    pstats.track_ms_p50, pstats.track_ms_p95, pstats.plane_ms_p50, pstats.plane_ms_p95,
    pstats.target_ms_p50, pstats.target_ms_p95, pstats.speed_ms_p50, pstats.speed_ms_p95,
    pstats.compensation_ms_p50, pstats.compensation_ms_p95,
    pstats.codec_ms_p50, pstats.codec_ms_p95, pstats.last_comp_mode.c_str(),
    static_cast<unsigned long long>(encode_offered),
    static_cast<unsigned long long>(enc_stats.frames_encoded),
    static_cast<unsigned long long>(encode_popped),
    static_cast<unsigned long long>(enc_stats.frames_dropped_input),
    static_cast<unsigned long long>(enc_stats.put_failures),
    static_cast<unsigned long long>(enc_stats.access_units),
    static_cast<unsigned long long>(encode_keyframes),
    static_cast<unsigned long long>(encode_bytes),
    enc_stats.latency_ms_p50, enc_stats.latency_ms_p95, enc_stats.latency_ms_max,
    static_cast<unsigned long long>(enc_stats.encoder_in_flight),
    static_cast<unsigned long long>(enc_stats.scale_failures));
  return 0;
}
