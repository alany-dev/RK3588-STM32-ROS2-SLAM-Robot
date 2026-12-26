// Copyright 2026 alany-dev (MIT). Ticket-19 production-path gate, depth.
//
// Feeds raw 1536x864 NV12 frames through the real production
// robot_webrtc::av::RknnModelExecutor (make_default_model_executor_factory ->
// load -> prepareInput -> run): RGA NV12->RGB888 stretch into the RKNN
// zero-copy input memory, native output copied by run().  Raw output bytes and
// per-frame metadata are written for the Python dequant/eval step.
//
// Build on the board from /home/cat/work/npu-bench/t19-av:
//   g++ -O2 -std=c++17 -Iinclude -Igen -I/home/cat/.local/include -I/usr/include/rga \
//     prod_gate/prod_gate_depth.cpp src/av/perception/model_executor.cpp \
//     src/av/perception/model_output.cpp src/av/perception/rknn_model.cpp \
//     -L/home/cat/.local/lib -Wl,-rpath,/home/cat/.local/lib -lrknnrt -lrga -lpthread \
//     -o prod_gate/prod_gate_depth
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

#include "robot_webrtc/av/perception/model_executor.hpp"
#include "robot_webrtc/av/perception/model_output.hpp"

using robot_webrtc::av::FrameView;
using robot_webrtc::av::InputMode;
using robot_webrtc::av::ModelExecutor;
using robot_webrtc::av::ModelKind;
using robot_webrtc::av::ModelSpec;
using robot_webrtc::av::RawModelOutput;
using robot_webrtc::av::RawTensor;
using robot_webrtc::av::TensorDtype;
using robot_webrtc::av::make_default_model_executor_factory;
using robot_webrtc::av::tensor_dtype_name;

namespace
{
struct Args
{
  std::string model;
  std::string list;
  std::string out_dir;
  std::string meta;
  int start = 0;
  int end = -1;
  int src_w = 1536;
  int src_h = 864;
  int input_w = 640;
  int input_h = 480;
};

struct Row
{
  std::string name;
  std::string path;
};

Args parse_args(int argc, char ** argv)
{
  Args args;
  for (int i = 1; i < argc; ++i) {
    const std::string key = argv[i];
    if (i + 1 >= argc && key != "--help") {
      std::fprintf(stderr, "missing value for %s\n", key.c_str());
      std::exit(2);
    }
    const std::string value = i + 1 < argc ? argv[++i] : "";
    if (key == "--model") {args.model = value;}
    else if (key == "--list") {args.list = value;}
    else if (key == "--out-dir") {args.out_dir = value;}
    else if (key == "--meta") {args.meta = value;}
    else if (key == "--start") {args.start = std::atoi(value.c_str());}
    else if (key == "--end") {args.end = std::atoi(value.c_str());}
    else if (key == "--src-w") {args.src_w = std::atoi(value.c_str());}
    else if (key == "--src-h") {args.src_h = std::atoi(value.c_str());}
    else if (key == "--input-w") {args.input_w = std::atoi(value.c_str());}
    else if (key == "--input-h") {args.input_h = std::atoi(value.c_str());}
    else {
      std::fprintf(stderr, "unknown argument %s\n", key.c_str());
      std::exit(2);
    }
  }
  if (args.model.empty() || args.list.empty() || args.out_dir.empty() || args.meta.empty()) {
    std::fprintf(stderr, "usage: prod_gate_depth --model M --list L --out-dir D --meta M.jsonl [--start N --end M]\n");
    std::exit(2);
  }
  return args;
}

std::vector<Row> read_list(const std::string & path)
{
  std::vector<Row> rows;
  std::ifstream in(path);
  if (!in) {
    std::fprintf(stderr, "cannot open list %s\n", path.c_str());
    std::exit(2);
  }
  std::string line;
  while (std::getline(in, line)) {
    while (!line.empty() && (line.back() == '\r' || line.back() == '\n')) {
      line.pop_back();
    }
    if (line.empty()) {
      continue;
    }
    const size_t tab = line.find('\t');
    Row row;
    if (tab != std::string::npos) {
      row.name = line.substr(0, tab);
      row.path = line.substr(tab + 1);
    } else {
      std::istringstream iss(line);
      iss >> row.name >> row.path;
    }
    if (!row.name.empty() && !row.path.empty()) {
      rows.push_back(row);
    }
  }
  return rows;
}

bool read_file(const std::string & path, std::vector<uint8_t> & out)
{
  std::ifstream in(path, std::ios::binary);
  if (!in) {
    return false;
  }
  in.seekg(0, std::ios::end);
  const std::streamoff size = in.tellg();
  if (size <= 0) {
    return false;
  }
  in.seekg(0, std::ios::beg);
  out.resize(static_cast<size_t>(size));
  in.read(reinterpret_cast<char *>(out.data()), size);
  return static_cast<bool>(in);
}

double ms_between(const std::chrono::steady_clock::time_point & a,
  const std::chrono::steady_clock::time_point & b)
{
  return std::chrono::duration<double, std::milli>(b - a).count();
}

double percentile(std::vector<double> values, double p)
{
  if (values.empty()) {
    return 0.0;
  }
  std::sort(values.begin(), values.end());
  const double pos = p * static_cast<double>(values.size() - 1);
  const size_t lo = static_cast<size_t>(std::floor(pos));
  const size_t hi = static_cast<size_t>(std::ceil(pos));
  const double frac = pos - static_cast<double>(lo);
  return values[lo] * (1.0 - frac) + values[hi] * frac;
}
}  // namespace

int main(int argc, char ** argv)
{
  Args args = parse_args(argc, argv);
  std::vector<Row> rows = read_list(args.list);
  if (args.end < 0 || args.end > static_cast<int>(rows.size())) {
    args.end = static_cast<int>(rows.size());
  }
  if (args.start < 0) {
    args.start = 0;
  }
  ModelSpec spec;
  spec.kind = ModelKind::kDepth;
  spec.model_path = args.model;
  spec.input_width = static_cast<uint32_t>(args.input_w);
  spec.input_height = static_cast<uint32_t>(args.input_h);
  spec.input_mode = InputMode::kStretch;
  spec.core_mask = 0;
  std::string error;
  const auto factory = make_default_model_executor_factory();
  std::unique_ptr<ModelExecutor> executor = factory(spec, error);
  if (!executor) {
    std::fprintf(stderr, "executor unavailable: %s\n", error.c_str());
    return 1;
  }
  if (!executor->load(spec, error)) {
    std::fprintf(stderr, "model load failed: %s\n", error.c_str());
    return 1;
  }
  std::fprintf(stderr, "backend=%s model=%s input=%dx%d stretch src=%dx%d frames=%d..%d\n",
    executor->backend(), args.model.c_str(), args.input_w, args.input_h,
    args.src_w, args.src_h, args.start, args.end);
  std::ofstream meta(args.meta);
  if (!meta) {
    std::fprintf(stderr, "cannot open meta %s\n", args.meta.c_str());
    return 2;
  }
  meta << std::setprecision(9);
  const size_t uv_offset = static_cast<size_t>(args.src_w) * static_cast<size_t>(args.src_h);
  const size_t frame_bytes = uv_offset * 3 / 2;
  std::vector<double> prepare_ms;
  std::vector<double> run_ms;
  int ok = 0;
  int failed = 0;
  for (int i = args.start; i < args.end; ++i) {
    const Row & row = rows[static_cast<size_t>(i)];
    std::vector<uint8_t> nv12;
    if (!read_file(row.path, nv12) || nv12.size() != frame_bytes) {
      std::fprintf(stderr, "[%d] %s: bad NV12 file %s (size %zu, expected %zu)\n",
        i, row.name.c_str(), row.path.c_str(), nv12.size(), frame_bytes);
      failed++;
      continue;
    }
    FrameView view;
    view.data = nv12.data();
    view.size = nv12.size();
    view.width = static_cast<uint32_t>(args.src_w);
    view.height = static_cast<uint32_t>(args.src_h);
    view.stride = static_cast<uint32_t>(args.src_w);
    view.aligned_height = static_cast<uint32_t>(args.src_h);
    view.uv_offset = uv_offset;
    view.frame_id = static_cast<uint64_t>(i + 1);
    view.capture_ts_mono_ns = 0;
    const auto t0 = std::chrono::steady_clock::now();
    if (!executor->prepareInput(view, error)) {
      std::fprintf(stderr, "[%d] %s: prepareInput failed: %s\n",
        i, row.name.c_str(), error.c_str());
      failed++;
      continue;
    }
    const auto t1 = std::chrono::steady_clock::now();
    RawModelOutput output;
    if (!executor->run(output, error)) {
      std::fprintf(stderr, "[%d] %s: run failed: %s\n",
        i, row.name.c_str(), error.c_str());
      failed++;
      continue;
    }
    const auto t2 = std::chrono::steady_clock::now();
    if (!output.ok || output.tensors.size() != 1) {
      std::fprintf(stderr, "[%d] %s: unexpected output contract: ok=%d tensors=%zu\n",
        i, row.name.c_str(), output.ok ? 1 : 0, output.tensors.size());
      failed++;
      continue;
    }
    const RawTensor & tensor = output.tensors[0];
    const std::string bin_path = args.out_dir + "/" + row.name + ".bin";
    std::ofstream bin(bin_path, std::ios::binary);
    if (!bin) {
      std::fprintf(stderr, "[%d] %s: cannot write %s\n",
        i, row.name.c_str(), bin_path.c_str());
      failed++;
      continue;
    }
    bin.write(reinterpret_cast<const char *>(tensor.bytes.data()),
      static_cast<std::streamsize>(tensor.bytes.size()));
    if (!bin) {
      std::fprintf(stderr, "[%d] %s: short write %s\n",
        i, row.name.c_str(), bin_path.c_str());
      failed++;
      continue;
    }
    int qmin = 0;
    int qmax = 0;
    long long qzeros = 0;
    double qmean = 0.0;
    if (tensor.dtype == TensorDtype::kInt8) {
      qmin = 127;
      qmax = -128;
      long long sum = 0;
      for (const uint8_t byte : tensor.bytes) {
        const int q = static_cast<int>(static_cast<int8_t>(byte));
        qmin = std::min(qmin, q);
        qmax = std::max(qmax, q);
        if (q == 0) {
          qzeros++;
        }
        sum += q;
      }
      if (!tensor.bytes.empty()) {
        qmean = static_cast<double>(sum) / static_cast<double>(tensor.bytes.size());
      }
    }
    const double pms = ms_between(t0, t1);
    const double rms = ms_between(t1, t2);
    prepare_ms.push_back(pms);
    run_ms.push_back(rms);
    ok++;
    meta << "{\"name\":\"" << row.name << "\",\"dtype\":\""
         << tensor_dtype_name(tensor.dtype) << "\",\"dims\":[";
    for (size_t d = 0; d < tensor.dims.size(); ++d) {
      if (d > 0) {
        meta << ",";
      }
      meta << tensor.dims[d];
    }
    meta << "],\"bytes\":" << tensor.bytes.size()
         << ",\"scale\":" << tensor.scale
         << ",\"zp\":" << tensor.zero_point
         << ",\"w_stride\":" << tensor.w_stride
         << ",\"h_stride\":" << tensor.h_stride
         << ",\"size_with_stride\":" << tensor.size_with_stride
         << ",\"prepare_ms\":" << pms
         << ",\"run_ms\":" << rms
         << ",\"qmin\":" << qmin
         << ",\"qmax\":" << qmax
         << ",\"qzeros\":" << qzeros
         << ",\"qmean\":" << qmean
         << "}\n";
    meta.flush();
    if ((i - args.start + 1) % 50 == 0) {
      std::fprintf(stderr, "  %d/%d\n", i - args.start + 1, args.end - args.start);
    }
  }
  meta.close();
  const double prep_p50 = percentile(prepare_ms, 0.50);
  const double prep_p95 = percentile(prepare_ms, 0.95);
  const double run_p50 = percentile(run_ms, 0.50);
  const double run_p95 = percentile(run_ms, 0.95);
  std::printf("{\"model\":\"%s\",\"backend\":\"%s\",\"start\":%d,\"end\":%d,"
    "\"frames_ok\":%d,\"frames_failed\":%d,\"prepare_ms_p50\":%.3f,"
    "\"prepare_ms_p95\":%.3f,\"run_ms_p50\":%.3f,\"run_ms_p95\":%.3f}\n",
    args.model.c_str(), executor->backend(), args.start, args.end, ok, failed,
    prep_p50, prep_p95, run_p50, run_p95);
  return failed == 0 ? 0 : 2;
}