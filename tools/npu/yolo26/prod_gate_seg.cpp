// Copyright 2026 alany-dev (MIT). Ticket-19 production-path gate, seg.
//
// Feeds raw 1536x864 NV12 frames through the real production
// robot_webrtc::av::RknnModelExecutor (factory -> load -> prepareInput -> run):
// RGA letterbox (114 grey) into the RKNN zero-copy input memory, native FP16
// outputs copied by run().  Raw output bytes + metadata go to disk for the
// Python decode/compare step.
//
// Build on the board from /home/cat/work/npu-bench/t19-av:
//   g++ -O2 -std=c++17 -Iinclude -Igen -I/home/cat/.local/include -I/usr/include/rga \
//     prod_gate/prod_gate_seg.cpp src/av/perception/model_executor.cpp \
//     src/av/perception/model_output.cpp src/av/perception/rknn_model.cpp \
//     -L/home/cat/.local/lib -Wl,-rpath,/home/cat/.local/lib -lrknnrt -lrga -lpthread \
//     -o prod_gate/prod_gate_seg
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
  int src_w = 1536;
  int src_h = 864;
  int input_w = 640;
  int input_h = 640;
  int core = 0;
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
    if (i + 1 >= argc) {
      std::fprintf(stderr, "missing value for %s\n", key.c_str());
      std::exit(2);
    }
    const std::string value = argv[++i];
    if (key == "--model") {args.model = value;}
    else if (key == "--list") {args.list = value;}
    else if (key == "--out-dir") {args.out_dir = value;}
    else if (key == "--meta") {args.meta = value;}
    else if (key == "--src-w") {args.src_w = std::atoi(value.c_str());}
    else if (key == "--src-h") {args.src_h = std::atoi(value.c_str());}
    else if (key == "--input-w") {args.input_w = std::atoi(value.c_str());}
    else if (key == "--input-h") {args.input_h = std::atoi(value.c_str());}
    else if (key == "--core") {args.core = std::atoi(value.c_str());}
    else {
      std::fprintf(stderr, "unknown argument %s\n", key.c_str());
      std::exit(2);
    }
  }
  if (args.model.empty() || args.list.empty() || args.out_dir.empty() || args.meta.empty()) {
    std::fprintf(stderr, "usage: prod_gate_seg --model M --list L --out-dir D --meta M.jsonl\n");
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
}  // namespace

int main(int argc, char ** argv)
{
  const Args args = parse_args(argc, argv);
  std::vector<Row> rows = read_list(args.list);
  ModelSpec spec;
  spec.kind = ModelKind::kSeg;
  spec.model_path = args.model;
  spec.input_width = static_cast<uint32_t>(args.input_w);
  spec.input_height = static_cast<uint32_t>(args.input_h);
  spec.input_mode = InputMode::kLetterbox;
  spec.letterbox_value = 114;
  spec.core_mask = args.core;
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
  std::fprintf(stderr, "backend=%s model=%s input=%dx%d letterbox src=%dx%d frames=%zu\n",
    executor->backend(), args.model.c_str(), args.input_w, args.input_h,
    args.src_w, args.src_h, rows.size());
  std::ofstream meta(args.meta);
  if (!meta) {
    std::fprintf(stderr, "cannot open meta %s\n", args.meta.c_str());
    return 2;
  }
  meta << std::setprecision(9);
  const size_t uv_offset = static_cast<size_t>(args.src_w) * static_cast<size_t>(args.src_h);
  const size_t frame_bytes = uv_offset * 3 / 2;
  int ok = 0;
  int failed = 0;
  for (size_t i = 0; i < rows.size(); ++i) {
    const Row & row = rows[i];
    std::vector<uint8_t> nv12;
    if (!read_file(row.path, nv12) || nv12.size() != frame_bytes) {
      std::fprintf(stderr, "[%zu] %s: bad NV12 file %s (size %zu, expected %zu)\n",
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
      std::fprintf(stderr, "[%zu] %s: prepareInput failed: %s\n",
        i, row.name.c_str(), error.c_str());
      failed++;
      continue;
    }
    const auto t1 = std::chrono::steady_clock::now();
    RawModelOutput output;
    if (!executor->run(output, error)) {
      std::fprintf(stderr, "[%zu] %s: run failed: %s\n",
        i, row.name.c_str(), error.c_str());
      failed++;
      continue;
    }
    const auto t2 = std::chrono::steady_clock::now();
    if (!output.ok || output.tensors.empty()) {
      std::fprintf(stderr, "[%zu] %s: empty output\n", i, row.name.c_str());
      failed++;
      continue;
    }
    bool write_ok = true;
    meta << "{\"name\":\"" << row.name << "\",\"prepare_ms\":" << ms_between(t0, t1)
         << ",\"run_ms\":" << ms_between(t1, t2) << ",\"tensors\":[";
    for (size_t t = 0; t < output.tensors.size(); ++t) {
      const RawTensor & tensor = output.tensors[t];
      const std::string bin_path = args.out_dir + "/" + row.name + "_out" +
        std::to_string(t) + ".bin";
      std::ofstream bin(bin_path, std::ios::binary);
      if (!bin) {
        write_ok = false;
        std::fprintf(stderr, "[%zu] %s: cannot write %s\n",
          i, row.name.c_str(), bin_path.c_str());
        break;
      }
      bin.write(reinterpret_cast<const char *>(tensor.bytes.data()),
        static_cast<std::streamsize>(tensor.bytes.size()));
      if (!bin) {
        write_ok = false;
        break;
      }
      if (t > 0) {
        meta << ",";
      }
      unsigned int u16min = 65535;
      unsigned int u16max = 0;
      long long u16zeros = 0;
      if (tensor.dtype == TensorDtype::kFloat16 && tensor.bytes.size() % 2 == 0) {
        const size_t n = tensor.bytes.size() / 2;
        const uint16_t * p = reinterpret_cast<const uint16_t *>(tensor.bytes.data());
        for (size_t k = 0; k < n; ++k) {
          const unsigned int v = p[k];
          u16min = std::min(u16min, v);
          u16max = std::max(u16max, v);
          if (v == 0) {
            u16zeros++;
          }
        }
      }
      meta << "{\"index\":" << t << ",\"dtype\":\"" << tensor_dtype_name(tensor.dtype)
           << "\",\"dims\":[";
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
           << ",\"u16_min\":" << u16min
           << ",\"u16_max\":" << u16max
           << ",\"u16_zeros\":" << u16zeros
           << "}";
    }
    meta << "]}\n";
    meta.flush();
    if (!write_ok) {
      failed++;
      continue;
    }
    ok++;
    std::fprintf(stderr, "  [%zu/%zu] %s prepare=%.2fms run=%.2fms tensors=%zu\n",
      i + 1, rows.size(), row.name.c_str(), ms_between(t0, t1), ms_between(t1, t2),
      output.tensors.size());
  }
  meta.close();
  std::printf("{\"model\":\"%s\",\"backend\":\"%s\",\"frames_ok\":%d,\"frames_failed\":%d}\n",
    args.model.c_str(), executor->backend(), ok, failed);
  return failed == 0 ? 0 : 2;
}