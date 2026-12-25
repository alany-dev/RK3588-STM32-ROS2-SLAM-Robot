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
// Board-side smoke/benchmark for the AV perception stage (ticket 19).
// Runs the real RKNN/RGA backend of robot_webrtc::av::PerceptionStage over a
// synthetic 1536x864 NV12 frame source at 30 fps, without ROS, and prints the
// same stage statistics the AV node publishes under perception.* diagnostics.
//
// Build on the board:
//   g++ -O2 -std=c++17 -Iinclude -Igen -I/home/cat/.local/include -I/usr/include/rga \
//     tools/npu/yolo26/perception_board_smoke.cpp \
//     src/av/perception/*.cpp src/av/frame/frame_pool.cpp src/av/frame/frame_meta.cpp \
//     src/common/metrics/latency_stats.cpp src/common/time/clock.cpp \
//     -L/home/cat/.local/lib -Wl,-rpath,/home/cat/.local/lib -lrknnrt -lrga -lpthread \
//     -o perception_board_smoke
// (gen/robot_webrtc/features.hpp must define ROBOT_WEBRTC_HAVE_RKNN 1 and
//  ROBOT_WEBRTC_HAVE_RGA 1).
#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "robot_webrtc/av/frame/frame_pool.hpp"
#include "robot_webrtc/av/perception/perception_stage.hpp"

namespace
{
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
using robot_webrtc::common::monotonic_now_ns;

struct Args
{
  std::string seg_model = "/home/cat/work/npu-bench/models/yolo26n-seg-rk3588.rknn";
  std::string depth_model = "/home/cat/work/npu-bench/models/yolo26n-depth-rk3588.rknn";
  std::string seg_cores = "auto,auto";
  std::string depth_cores = "auto,auto";
  std::string worker_cpus;
  std::string control_cpus;
  std::string json;
  int seg_workers = 2;
  int depth_workers = 2;
  int target_fps = 10;
  int seconds = 5;
  int max_rga = 2;
  int adaptive = 0;
  int dup = 1;
  int writer_hz = 30;
  int seg_input_w = 640;
  int seg_input_h = 640;
  int depth_input_w = 768;
  int depth_input_h = 768;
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
    else if (key == "--json") {args.json = value;}
    else if (key == "--seg-input") {parse_dims(value, args.seg_input_w, args.seg_input_h);}
    else if (key == "--depth-input") {parse_dims(value, args.depth_input_w, args.depth_input_h);}
    else {
      std::fprintf(stderr, "unknown argument %s\n", key.c_str());
      std::exit(2);
    }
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

  std::mutex result_mutex;
  int results = 0;
  int seg_ok = 0;
  int depth_ok = 0;
  int seg_stale = 0;
  std::string seg_contract;
  std::string depth_contract;
  std::string first_seg_error;
  std::string first_depth_error;
  PerceptionStage stage(config);
  stage.set_result_sink(
    [&](PerceptionFrameResult && result, int64_t) {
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
    });
  std::string error;
  if (!stage.start(error)) {
    std::fprintf(stderr, "perception start failed: %s\n", error.c_str());
    return 1;
  }

  const uint32_t width = 1536;
  const uint32_t height = 864;
  const uint32_t stride = width;
  const uint32_t aligned_height = height;
  const size_t uv_offset = static_cast<size_t>(stride) * aligned_height;
  const size_t frame_bytes = uv_offset * 3 / 2;
  const size_t pool_capacity = 8;
  FramePool pool(pool_capacity, "smoke", 500'000'000);
  std::vector<std::vector<uint8_t>> buffers(pool_capacity);
  for (size_t i = 0; i < pool_capacity; ++i) {
    buffers[i].assign(frame_bytes, 0x80);
    pool.set_buffer(static_cast<uint32_t>(i), -1, buffers[i].data(), frame_bytes);
  }

  const int64_t start_ns = monotonic_now_ns();
  const int64_t duration_ns = static_cast<int64_t>(args.seconds) * 1'000'000'000LL;
  const int64_t period_ns = 1'000'000'000LL / std::max(1, args.writer_hz);
  int64_t next_ns = start_ns + period_ns;
  uint64_t frame_id = 0;
  int acquire_failures = 0;
  while (monotonic_now_ns() - start_ns < duration_ns) {
    const int64_t now_ns = monotonic_now_ns();
    if (now_ns < next_ns) {
      std::this_thread::sleep_for(std::chrono::nanoseconds(next_ns - now_ns));
    }
    const int64_t capture_ns = monotonic_now_ns();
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
    meta.ros_frame_id = "smoke";
    meta.camera_model = "synthetic";
    FrameLease lease = pool.acquire(meta, "smoke", capture_ns, FramePriority::kHigh);
    if (!lease.valid()) {
      acquire_failures++;
      continue;
    }
    stage.offer(lease, capture_ns);
    next_ns += period_ns;
  }

  // Drain the in-flight window (bounded by join timeout + model latency).
  const int64_t drain_deadline = monotonic_now_ns() + 2'500'000'000LL;
  while (monotonic_now_ns() < drain_deadline) {
    const PerceptionStageStats stats = stage.stats();
    if (stats.in_flight == 0 && stats.frames_joined >= stats.frames_dispatched) {
      break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  PerceptionStageStats stats = stage.stats();
  stage.stop();
  if (!args.json.empty() && std::freopen(args.json.c_str(), "w", stdout) == nullptr) {
    std::fprintf(stderr, "cannot open json output: %s\n", args.json.c_str());
    return 1;
  }

  std::printf(
    "{\"seg_model\":\"%s\",\"depth_model\":\"%s\",\"seg_input\":\"%dx%d\",\"depth_input\":\"%dx%d\","
    "\"seg_cores\":\"%s\",\"depth_cores\":\"%s\",\"seg_workers\":%d,\"depth_workers\":%d,"
    "\"target_fps\":%d,\"adaptive\":%d,\"max_rga\":%d,\"dup\":%d,"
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
    "\"seg_error\":\"%s\",\"depth_error\":\"%s\"}",
    args.seg_model.c_str(), args.depth_model.c_str(),
    args.seg_input_w, args.seg_input_h, args.depth_input_w, args.depth_input_h,
    args.seg_cores.c_str(), args.depth_cores.c_str(), args.seg_workers, args.depth_workers,
    args.target_fps, args.adaptive, args.max_rga, args.dup,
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
    first_seg_error.c_str(), first_depth_error.c_str());
  return 0;
}
