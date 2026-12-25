// RKNN 2.3.2+ benchmark harness for RK3588 (YOLO26n-seg 640 / YOLO26n-depth 768 FP16).
// WP0 additions: pool+post (CPU seg decode / depth decode), CORE_0_1_2 masks (e.g. 7,7),
// batch N single-model throughput (N contexts; RKNN 2.3.2 has no batch-dim API),
// schema version + model SHA256 + 1 Hz monitor samples.
//
// Build on RK3588:
//   g++ -O3 -std=c++17 tools/npu/yolo26/bench_rknn.cpp tools/npu/yolo26/seg_decode.cpp \
//     -I tools/npu/yolo26 \
//     -I/home/cat/.local/include -L/home/cat/.local/lib -Wl,-rpath,/home/cat/.local/lib -lrknnrt -o /tmp/bench_rknn
//
// Modes:
//   info   <model>
//   single --model M [--core auto|0|1|2|7|all] [--runs 100] [--warmup 10] [--post none|seg|depth|both]
//          [--src-w 1536 --src-h 864] [--input-file seg_in_640.rgb] [--depth-post-w 1536 --depth-post-h 864] [--json out]
//   pool   --seg-model S --depth-model D [--seg-cores 7,7] [--depth-cores 7,7] [--seg-ctx 2] [--depth-ctx 2]
//          [--fps 10] [--seconds 10] [--window 4] [--dup 1] [--pin-a55] [--post none|seg|depth|both]
//          [--seg-input-file seg_in_640.rgb --depth-input-file depth_in_768.rgb]
//          [--src-w 1536 --src-h 864] [--depth-post-w 1536 --depth-post-h 864] [--monitor-hz 1] [--json out]
//   mem    --seg-model S --depth-model D [--seg-ctx 2] [--depth-ctx 2] [--seg-cores 0,1] [--depth-cores 2,0] [--dup 1] [--json out]
//   batch  --model M --batch 1|2|3 [--cores auto,auto,auto] [--seconds 5] [--input-file raw.rgb] [--json out]

#include "seg_decode.hpp"

#include <rknn_api.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <fstream>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <numeric>
#include <sched.h>
#include <string>
#include <thread>
#include <vector>

namespace {

double now_ms() {
  return std::chrono::duration<double, std::milli>(
             std::chrono::steady_clock::now().time_since_epoch())
      .count();
}

uint64_t now_ns() {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
             std::chrono::steady_clock::now().time_since_epoch())
      .count();
}

std::vector<uint8_t> read_file(const std::string& path) {
  std::ifstream f(path, std::ios::binary);
  if (!f) {
    std::fprintf(stderr, "cannot open: %s\n", path.c_str());
    std::exit(1);
  }
  return std::vector<uint8_t>((std::istreambuf_iterator<char>(f)),
                              std::istreambuf_iterator<char>());
}

std::string read_sys(const std::string& path) {
  std::ifstream f(path);
  std::string s;
  if (f) std::getline(f, s);
  return s;
}

long read_rss_kb(const char* key) {
  std::ifstream f("/proc/self/status");
  std::string line;
  while (std::getline(f, line)) {
    if (line.rfind(key, 0) == 0) {
      long v = 0;
      std::sscanf(line.c_str() + std::strlen(key), "%ld", &v);
      return v;
    }
  }
  return -1;
}

inline float half_to_float(uint16_t h) {
  uint32_t sign = (uint32_t)(h & 0x8000u) << 16;
  uint32_t exp = (h >> 10) & 0x1fu;
  uint32_t mant = h & 0x3ffu;
  uint32_t f;
  if (exp == 0) {
    if (mant == 0) {
      f = sign;
    } else {
      exp = 127 - 15 + 1;
      while (!(mant & 0x400u)) {
        mant <<= 1;
        exp--;
      }
      mant &= 0x3ffu;
      f = sign | (exp << 23) | (mant << 13);
    }
  } else if (exp == 31) {
    f = sign | 0x7f800000u | (mant << 13);
  } else {
    f = sign | ((exp + 127 - 15) << 23) | (mant << 13);
  }
  float out;
  std::memcpy(&out, &f, sizeof(out));
  return out;
}

std::string shell_quote(const std::string& s) {
  std::string o = "'";
  for (char c : s) {
    if (c == '\'') o += "'\\''";
    else o += c;
  }
  o += "'";
  return o;
}

std::string sha256_file(const std::string& path) {
  std::string cmd = "sha256sum -- " + shell_quote(path) + " 2>/dev/null";
  FILE* p = popen(cmd.c_str(), "r");
  if (!p) return "";
  char buf[256];
  std::string first;
  if (std::fgets(buf, sizeof(buf), p)) first = buf;
  pclose(p);
  size_t sp = first.find(' ');
  if (sp == std::string::npos) sp = first.find('\t');
  if (sp == std::string::npos) return "";
  return first.substr(0, sp);
}

int round_half_even(double x) { return (int)std::nearbyint(x); }

yolo26::Letterbox make_letterbox(int img_w, int img_h, int input_w, int input_h) {
  yolo26::Letterbox lb;
  lb.img_w = img_w;
  lb.img_h = img_h;
  lb.input_w = input_w;
  lb.input_h = input_h;
  double scale = std::min((double)input_w / img_w, (double)input_h / img_h);
  lb.new_w = round_half_even(img_w * scale);
  lb.new_h = round_half_even(img_h * scale);
  lb.pad_l = (input_w - lb.new_w) / 2;
  lb.pad_t = (input_h - lb.new_h) / 2;
  return lb;
}

struct Thermal {
  double npu_c = -1;
  double max_c = -1;
  std::map<std::string, double> zones;
};

Thermal read_thermal() {
  Thermal t;
  for (int i = 0; i < 32; ++i) {
    std::string base = "/sys/class/thermal/thermal_zone" + std::to_string(i);
    std::string type = read_sys(base + "/type");
    if (type.empty()) continue;
    std::string v = read_sys(base + "/temp");
    if (v.empty()) continue;
    double c = std::atof(v.c_str()) / 1000.0;
    t.zones[type] = c;
    if (t.max_c < 0 || c > t.max_c) t.max_c = c;
    if (type == "npu-thermal") t.npu_c = c;
  }
  return t;
}

// Core token semantics (backwards compatible + CORE_0_1_2):
//   auto / "" -> 0 (RKNN_NPU_CORE_AUTO), all -> 0xffff
//   0 / 1 / 2 -> single core masks 1 / 2 / 4 (old CLI)
//   3..7      -> combined masks (3=0_1, 5=0_2, 6=1_2, 7=CORE_0_1_2)
//   0_1_2     -> 7
int parse_core_token(const std::string& tok) {
  if (tok.empty() || tok == "auto") return RKNN_NPU_CORE_AUTO;
  if (tok == "all") return RKNN_NPU_CORE_ALL;
  if (tok == "0_1_2" || tok == "core012" || tok == "CORE_0_1_2") return 7;
  if (tok == "0") return 1;
  if (tok == "1") return 2;
  if (tok == "2") return 4;
  int v = std::atoi(tok.c_str());
  if (v >= 3 && v <= 7) return v;
  std::fprintf(stderr, "bad core token: %s\n", tok.c_str());
  std::exit(2);
}

int parse_core_mask(const std::string& s) {
  if (s == "auto" || s.empty()) return RKNN_NPU_CORE_AUTO;
  int mask = 0;
  size_t pos = 0;
  while (pos <= s.size()) {
    size_t comma = s.find(',', pos);
    std::string tok = s.substr(pos, comma == std::string::npos ? std::string::npos : comma - pos);
    if (!tok.empty()) mask |= parse_core_token(tok);
    if (comma == std::string::npos) break;
    pos = comma + 1;
  }
  return mask;
}

std::vector<int> parse_cores(const std::string& s) {
  std::vector<int> out;
  size_t pos = 0;
  while (pos <= s.size()) {
    size_t comma = s.find(',', pos);
    std::string tok = s.substr(pos, comma == std::string::npos ? std::string::npos : comma - pos);
    if (!tok.empty()) out.push_back(parse_core_token(tok));
    if (comma == std::string::npos) break;
    pos = comma + 1;
  }
  return out;
}

enum class PostMode { None, Seg, Depth, Both };

PostMode parse_post_mode(const std::string& s) {
  if (s.empty() || s == "none") return PostMode::None;
  if (s == "seg") return PostMode::Seg;
  if (s == "depth") return PostMode::Depth;
  if (s == "both") return PostMode::Both;
  std::fprintf(stderr, "bad --post: %s (expected none|seg|depth|both)\n", s.c_str());
  std::exit(2);
}

const char* post_mode_name(PostMode m) {
  switch (m) {
    case PostMode::None: return "none";
    case PostMode::Seg: return "seg";
    case PostMode::Depth: return "depth";
    case PostMode::Both: return "both";
  }
  return "?";
}

const char* type_name(int t) {
  switch (t) {
    case RKNN_TENSOR_FLOAT32: return "FP32";
    case RKNN_TENSOR_FLOAT16: return "FP16";
    case RKNN_TENSOR_INT8: return "INT8";
    case RKNN_TENSOR_UINT8: return "UINT8";
    case RKNN_TENSOR_INT16: return "INT16";
    case RKNN_TENSOR_UINT16: return "UINT16";
    default: return "?";
  }
}

const char* fmt_name(int f) {
  switch (f) {
    case RKNN_TENSOR_NCHW: return "NCHW";
    case RKNN_TENSOR_NHWC: return "NHWC";
    case RKNN_TENSOR_NC1HWC2: return "NC1HWC2";
    case RKNN_TENSOR_UNDEFINED: return "UNDEF";
    default: return "?";
  }
}

std::string attr_json(const rknn_tensor_attr& a) {
  std::string s = "{";
  s += "\"name\":\"" + std::string(a.name) + "\",";
  s += "\"dims\":[";
  for (uint32_t i = 0; i < a.n_dims; ++i) {
    if (i) s += ",";
    s += std::to_string(a.dims[i]);
  }
  s += "],";
  s += "\"type\":\"" + std::string(type_name(a.type)) + "\",";
  s += "\"fmt\":\"" + std::string(fmt_name(a.fmt)) + "\",";
  s += "\"size\":" + std::to_string(a.size) + ",";
  s += "\"size_with_stride\":" + std::to_string(a.size_with_stride) + ",";
  s += "\"w_stride\":" + std::to_string(a.w_stride) + ",";
  s += "\"pass_through\":" + std::to_string((int)a.pass_through) + ",";
  s += "\"qnt_type\":" + std::to_string((int)a.qnt_type) + ",";
  s += "\"zp\":" + std::to_string(a.zp) + ",";
  {
    char sbuf[64];
    std::snprintf(sbuf, sizeof(sbuf), "%.9g", (double)a.scale);
    s += "\"scale\":" + std::string(sbuf) + ",";
  }
  s += "\"fl\":" + std::to_string((int)a.fl);
  s += "}";
  return s;
}

void print_attr(const char* tag, const rknn_tensor_attr& a) {
  std::printf("%s idx=%u name=%s dims=[", tag, a.index, a.name);
  for (uint32_t i = 0; i < a.n_dims; ++i) std::printf("%s%u", i ? "," : "", a.dims[i]);
  std::printf("] type=%s fmt=%s size=%u sws=%u w_stride=%u pass=%u qnt=%d zp=%d scale=%g fl=%d\n",
              type_name(a.type), fmt_name(a.fmt), a.size, a.size_with_stride, a.w_stride,
              (unsigned)a.pass_through, (int)a.qnt_type, a.zp, (double)a.scale, (int)a.fl);
}

struct Percentiles {
  double p50 = 0, p95 = 0, p99 = 0, max = 0, mean = 0;
  size_t n = 0;
};

Percentiles pct(std::vector<double> v) {
  Percentiles p;
  if (v.empty()) return p;
  std::sort(v.begin(), v.end());
  p.n = v.size();
  auto at = [&](double q) {
    size_t idx = (size_t)std::ceil(q * v.size()) - 1;
    if (idx >= v.size()) idx = v.size() - 1;
    return v[idx];
  };
  p.p50 = at(0.50);
  p.p95 = at(0.95);
  p.p99 = at(0.99);
  p.max = v.back();
  p.mean = std::accumulate(v.begin(), v.end(), 0.0) / v.size();
  return p;
}

std::string pct_json(const Percentiles& p) {
  char buf[256];
  std::snprintf(buf, sizeof(buf),
                "{\"n\":%zu,\"mean\":%.3f,\"p50\":%.3f,\"p95\":%.3f,\"p99\":%.3f,\"max\":%.3f}",
                p.n, p.mean, p.p50, p.p95, p.p99, p.max);
  return buf;
}

struct Args {
  std::map<std::string, std::string> kv;
  bool has(const std::string& k) const { return kv.count(k) > 0; }
  std::string get(const std::string& k, const std::string& d = "") const {
    auto it = kv.find(k);
    return it == kv.end() ? d : it->second;
  }
  int get_int(const std::string& k, int d = 0) const {
    return has(k) ? std::atoi(kv.at(k).c_str()) : d;
  }
  double get_double(const std::string& k, double d = 0) const {
    return has(k) ? std::atof(kv.at(k).c_str()) : d;
  }
};

Args parse_args(int argc, char** argv, int start) {
  Args a;
  for (int i = start; i < argc; ++i) {
    std::string k = argv[i];
    if (k.rfind("--", 0) != 0) continue;
    k = k.substr(2);
    std::string v;
    if (i + 1 < argc && std::string(argv[i + 1]).rfind("--", 0) != 0) v = argv[++i];
    else v = "1";
    a.kv[k] = v;
  }
  return a;
}

// Seg postprocess optimization options (defaults reproduce the WP0 reference path).
yolo26::MaskMode parse_seg_mask_mode(const std::string& s) {
  if (s.empty() || s == "image") return yolo26::MaskMode::Image;
  if (s == "model") return yolo26::MaskMode::Model;
  if (s == "proto") return yolo26::MaskMode::Proto;
  std::fprintf(stderr, "bad --seg-mask-mode: %s (expected image|model|proto)\n", s.c_str());
  std::exit(2);
}

yolo26::AffinityMode parse_seg_affinity(const std::string& s) {
  if (s.empty() || s == "none") return yolo26::AffinityMode::None;
  if (s == "a55") return yolo26::AffinityMode::A55;
  if (s == "a76") return yolo26::AffinityMode::A76;
  if (s == "all") return yolo26::AffinityMode::All;
  std::fprintf(stderr, "bad --seg-affinity: %s (expected none|a55|a76|all)\n", s.c_str());
  std::exit(2);
}

const char* seg_mask_mode_name(yolo26::MaskMode m) {
  switch (m) {
    case yolo26::MaskMode::Model: return "model";
    case yolo26::MaskMode::Proto: return "proto";
    default: return "image";
  }
}

const char* seg_affinity_name(yolo26::AffinityMode m) {
  switch (m) {
    case yolo26::AffinityMode::A55: return "a55";
    case yolo26::AffinityMode::A76: return "a76";
    case yolo26::AffinityMode::All: return "all";
    default: return "none";
  }
}

yolo26::SegPostOptions make_seg_post_options(const Args& a, int nc, int n_coeff) {
  yolo26::SegPostOptions sp;
  sp.nc = nc;
  sp.n_coeff = n_coeff;
  sp.mask_mode = parse_seg_mask_mode(a.get("seg-mask-mode", "image"));
  sp.threads = a.get_int("seg-threads", 1);
  sp.simd = a.get_int("seg-simd", 0) != 0;
  sp.fast_bilinear = a.get_int("seg-fast-bilinear", 0) != 0;
  sp.reuse_output = a.get_int("seg-reuse", 0) != 0;
  sp.worker_affinity = parse_seg_affinity(a.get("seg-affinity", "none"));
  return sp;
}

// One RKNN context with zero-copy input (UINT8 NHWC) and native NHWC output mems.
struct RKEngine {
  rknn_context ctx = 0;
  rknn_input_output_num io{};
  rknn_tensor_attr in_attr{};
  std::vector<rknn_tensor_attr> out_attrs;
  std::vector<rknn_tensor_attr> out_std_attrs;
  rknn_tensor_mem* in_mem = nullptr;
  std::vector<rknn_tensor_mem*> out_mems;
  rknn_mem_size mem_size{};
  std::string api_version;
  std::string drv_version;
  int core_mask = RKNN_NPU_CORE_AUTO;
  bool owns_base = true;

  bool init_from_data(const std::vector<uint8_t>& model, int mask, bool zero_copy) {
    core_mask = mask;
    int ret = rknn_init(&ctx, const_cast<uint8_t*>(model.data()), model.size(), 0, nullptr);
    if (ret < 0) {
      std::fprintf(stderr, "rknn_init failed: %d\n", ret);
      return false;
    }
    owns_base = true;
    if (!post_init(mask, zero_copy)) return false;
    return true;
  }

  bool dup_from(const RKEngine& base, int mask, bool zero_copy) {
    core_mask = mask;
    int ret = rknn_dup_context(const_cast<rknn_context*>(&base.ctx), &ctx);
    if (ret < 0) {
      std::fprintf(stderr, "rknn_dup_context failed: %d\n", ret);
      return false;
    }
    owns_base = false;
    if (!post_init(mask, zero_copy)) return false;
    return true;
  }

  bool post_init(int mask, bool zero_copy) {
    int ret = 0;
    rknn_sdk_version ver{};
    if (rknn_query(ctx, RKNN_QUERY_SDK_VERSION, &ver, sizeof(ver)) == 0) {
      api_version = ver.api_version;
      drv_version = ver.drv_version;
    }
    if (rknn_query(ctx, RKNN_QUERY_IN_OUT_NUM, &io, sizeof(io)) != 0) {
      std::fprintf(stderr, "query IN_OUT_NUM failed\n");
      return false;
    }
    if (rknn_query(ctx, RKNN_QUERY_MEM_SIZE, &mem_size, sizeof(mem_size)) != 0) {
      std::memset(&mem_size, 0, sizeof(mem_size));
    }
    in_attr.index = 0;
    rknn_query(ctx, RKNN_QUERY_NATIVE_INPUT_ATTR, &in_attr, sizeof(in_attr));
    out_attrs.resize(io.n_output);
    out_std_attrs.assign(io.n_output, rknn_tensor_attr{});
    for (uint32_t i = 0; i < io.n_output; ++i) {
      out_attrs[i].index = i;
      rknn_query(ctx, RKNN_QUERY_NATIVE_NHWC_OUTPUT_ATTR, &out_attrs[i], sizeof(out_attrs[i]));
      out_std_attrs[i].index = i;
      rknn_query(ctx, RKNN_QUERY_OUTPUT_ATTR, &out_std_attrs[i], sizeof(out_std_attrs[i]));
    }
    ret = rknn_set_core_mask(ctx, (rknn_core_mask)mask);
    if (ret < 0) {
      std::fprintf(stderr, "rknn_set_core_mask(%d) failed: %d\n", mask, ret);
      return false;
    }
    if (zero_copy) {
      // FP16-native input -> UINT8 NHWC with pass_through=0: RKNN runtime normalizes on NPU.
      // Native NHWC input attr dims are [1, H, W, C] (confirmed with 736x416 depth).
      uint32_t h = in_attr.dims[1], w = in_attr.dims[2], c = in_attr.dims[3];
      uint32_t wstride = in_attr.w_stride ? in_attr.w_stride : w;
      in_attr.type = RKNN_TENSOR_UINT8;
      in_attr.fmt = RKNN_TENSOR_NHWC;
      in_attr.pass_through = 0;
      in_attr.h_stride = 0;
      in_attr.size = h * wstride * c;
      in_attr.size_with_stride = h * wstride * c;
      in_attr.n_elems = h * wstride * c;
      in_mem = rknn_create_mem(ctx, in_attr.size_with_stride);
      if (!in_mem) {
        std::fprintf(stderr, "rknn_create_mem(input) failed\n");
        return false;
      }
      ret = rknn_set_io_mem(ctx, in_mem, &in_attr);
      if (ret < 0) {
        std::fprintf(stderr, "rknn_set_io_mem(input) failed: %d\n", ret);
        return false;
      }
      for (uint32_t i = 0; i < io.n_output; ++i) {
        rknn_tensor_mem* m = rknn_create_mem(ctx, out_attrs[i].size_with_stride);
        if (!m) {
          std::fprintf(stderr, "rknn_create_mem(out%u) failed\n", i);
          return false;
        }
        out_mems.push_back(m);
        ret = rknn_set_io_mem(ctx, m, &out_attrs[i]);
        if (ret < 0) {
          std::fprintf(stderr, "rknn_set_io_mem(out%u) failed: %d\n", i, ret);
          return false;
        }
      }
    }
    return true;
  }

  int run() { return rknn_run(ctx, nullptr); }

  void release() {
    if (in_mem) {
      rknn_destroy_mem(ctx, in_mem);
      in_mem = nullptr;
    }
    for (auto* m : out_mems) {
      if (m) rknn_destroy_mem(ctx, m);
    }
    out_mems.clear();
    if (ctx) {
      rknn_destroy(ctx);
      ctx = 0;
    }
  }
};

struct SegOutInfo {
  int det_idx = -1;
  int proto_idx = -1;
  int rows = 0;
  int anchors = 0;
  int proto_h = 0;
  int proto_w = 0;
  int n_coeff = 0;
  int nc = 0;
};

SegOutInfo detect_seg_outputs(const RKEngine& e) {
  SegOutInfo info;
  int n3d = 0;
  for (size_t i = 0; i < e.out_attrs.size(); ++i) {
    const auto& a = e.out_attrs[i];
    if (a.n_dims == 4 && a.dims[3] == 32) {
      info.proto_idx = (int)i;
      info.proto_h = (int)a.dims[1];
      info.proto_w = (int)a.dims[2];
      info.n_coeff = (int)a.dims[3];
    } else if (a.n_dims == 3) {
      n3d++;
      info.det_idx = (int)i;
      info.rows = (int)a.dims[1];
      info.anchors = (int)a.dims[2];
    }
  }
  // Full-graph outputs have exactly one 3D detections tensor. Split-head INT8
  // exports (boxes/scores/coeffs, 3 x 3D outputs) are intentionally rejected.
  if (n3d != 1 || info.proto_idx < 0 || info.rows <= 4 + info.n_coeff) {
    info.det_idx = -1;
    info.proto_idx = -1;
    return info;
  }
  info.nc = info.rows - 4 - info.n_coeff;
  return info;
}

struct SegPostRunner {
  SegOutInfo info;
  yolo26::SegPostOptions opt;
  yolo26::Letterbox lb;
  yolo26::SegDecoder dec;
  std::vector<yolo26::SegDetection> dets;
  std::atomic<long long> dets_total{0};
  std::atomic<long long> mask_pixels_total{0};
  std::atomic<int> errors{0};

  SegPostRunner(const SegOutInfo& i, const yolo26::SegPostOptions& o, const yolo26::Letterbox& l)
      : info(i), opt(o), lb(l), dec(o) {}

  void run(RKEngine& eng, int frame_id) {
    (void)frame_id;
    if (info.det_idx < 0 || info.proto_idx < 0 ||
        eng.out_mems.size() <= (size_t)std::max(info.det_idx, info.proto_idx)) {
      errors.fetch_add(1);
      return;
    }
    if (eng.out_attrs[info.det_idx].type != RKNN_TENSOR_FLOAT16 ||
        eng.out_attrs[info.proto_idx].type != RKNN_TENSOR_FLOAT16) {
      errors.fetch_add(1);
      return;
    }
    yolo26::RawTensor dt;
    dt.data = eng.out_mems[info.det_idx]->virt_addr;
    dt.bytes = eng.out_mems[info.det_idx]->size;
    dt.type = yolo26::ScalarType::F16;
    yolo26::RawTensor pt;
    pt.data = eng.out_mems[info.proto_idx]->virt_addr;
    pt.bytes = eng.out_mems[info.proto_idx]->size;
    pt.type = yolo26::ScalarType::F16;
    yolo26::SegDecodeStats st;
    try {
      dec.decode(dt, info.anchors, pt, info.proto_h, info.proto_w, yolo26::ProtoLayout::NHWC, lb,
                 dets, &st);
    } catch (...) {
      errors.fetch_add(1);
      return;
    }
    long long px = 0;
    for (const auto& d : dets) px += (long long)d.mask.size();
    dets_total.fetch_add((long long)dets.size());
    mask_pixels_total.fetch_add(px);
  }
};

enum class DepthFormat { F16, F32, INT8, UINT8 };

struct DepthDecoder {
  int out_w = 0;
  int out_h = 0;
  int last_w = 0;
  int last_h = 0;
  long last_valid = 0;
  std::vector<float> buf;
  std::vector<float> resized;
  std::vector<int> xs0, xs1, ys0, ys1;
  std::vector<float> xa, ya;

  void init(int ow, int oh) {
    out_w = ow;
    out_h = oh;
  }

  void prepare(int w, int h) {
    last_w = w;
    last_h = h;
    xs0.resize(out_w);
    xs1.resize(out_w);
    xa.resize(out_w);
    ys0.resize(out_h);
    ys1.resize(out_h);
    ya.resize(out_h);
    const double sx = (w > 1 && out_w > 1) ? (double)(w - 1) / (double)(out_w - 1) : 0.0;
    const double sy = (h > 1 && out_h > 1) ? (double)(h - 1) / (double)(out_h - 1) : 0.0;
    for (int x = 0; x < out_w; ++x) {
      double fx = x * sx;
      int ix = (int)std::floor(fx);
      if (ix > w - 1) ix = w - 1;
      xs0[x] = ix;
      xs1[x] = std::min(ix + 1, w - 1);
      xa[x] = (float)(fx - ix);
    }
    for (int y = 0; y < out_h; ++y) {
      double fy = y * sy;
      int iy = (int)std::floor(fy);
      if (iy > h - 1) iy = h - 1;
      ys0[y] = iy;
      ys1[y] = std::min(iy + 1, h - 1);
      ya[y] = (float)(fy - iy);
    }
  }

  bool decode(const void* raw, int h, int w, DepthFormat fmt, int qnt_type, int zp, float scale,
              int fl, double* convert_ms, double* resize_ms) {
    const size_t n = (size_t)h * w;
    buf.resize(n);
    double t0 = now_ms();
    if (fmt == DepthFormat::F16) {
      const uint16_t* p = (const uint16_t*)raw;
      for (size_t i = 0; i < n; ++i) buf[i] = half_to_float(p[i]);
    } else if (fmt == DepthFormat::F32) {
      std::memcpy(buf.data(), raw, n * sizeof(float));
    } else if (fmt == DepthFormat::INT8) {
      const int8_t* q = (const int8_t*)raw;
      if (qnt_type == (int)RKNN_TENSOR_QNT_AFFINE_ASYMMETRIC) {
        for (size_t i = 0; i < n; ++i) buf[i] = ((float)q[i] - (float)zp) * scale;
      } else if (qnt_type == (int)RKNN_TENSOR_QNT_DFP) {
        for (size_t i = 0; i < n; ++i) buf[i] = std::ldexp((float)q[i], -fl);
      } else {
        for (size_t i = 0; i < n; ++i) buf[i] = (float)q[i];
      }
    } else {
      const uint8_t* q = (const uint8_t*)raw;
      if (qnt_type == (int)RKNN_TENSOR_QNT_AFFINE_ASYMMETRIC) {
        for (size_t i = 0; i < n; ++i) buf[i] = ((float)q[i] - (float)zp) * scale;
      } else if (qnt_type == (int)RKNN_TENSOR_QNT_DFP) {
        for (size_t i = 0; i < n; ++i) buf[i] = std::ldexp((float)q[i], -fl);
      } else {
        for (size_t i = 0; i < n; ++i) buf[i] = (float)q[i];
      }
    }
    double t1 = now_ms();
    const float* final = buf.data();
    int fw = w;
    int fh = h;
    if (out_w > 0 && out_h > 0 && (out_w != w || out_h != h)) {
      if (last_w != w || last_h != h) prepare(w, h);
      resized.resize((size_t)out_w * out_h);
      for (int y = 0; y < out_h; ++y) {
        const float* r0 = &buf[(size_t)ys0[y] * w];
        const float* r1 = &buf[(size_t)ys1[y] * w];
        const float fy = ya[y];
        float* dst = &resized[(size_t)y * out_w];
        for (int x = 0; x < out_w; ++x) {
          const float fx = xa[x];
          const float top = r0[xs0[x]] * (1.0f - fx) + r0[xs1[x]] * fx;
          const float bot = r1[xs0[x]] * (1.0f - fx) + r1[xs1[x]] * fx;
          dst[x] = top * (1.0f - fy) + bot * fy;
        }
      }
      final = resized.data();
      fw = out_w;
      fh = out_h;
    }
    double t2 = now_ms();
    long valid = 0;
    for (size_t i = 0; i < (size_t)fw * fh; ++i) {
      const float v = final[i];
      if (std::isfinite(v) && v > 0.001f && v < 100.0f) valid++;
    }
    last_valid = valid;
    if (convert_ms) *convert_ms = t1 - t0;
    if (resize_ms) *resize_ms = t2 - t1;
    return true;
  }
};

struct DepthPostRunner {
  DepthDecoder dec;
  std::vector<double> convert_ms;
  std::vector<double> resize_ms;
  std::atomic<long long> valid_total{0};
  std::atomic<int> errors{0};

  void run(RKEngine& eng, int frame_id) {
    (void)frame_id;
    if (eng.out_mems.empty() || !eng.out_mems[0] || eng.out_attrs.empty()) {
      errors.fetch_add(1);
      return;
    }
    const auto& a = eng.out_attrs[0];
    const auto& qa = (eng.out_std_attrs.size() > 0) ? eng.out_std_attrs[0] : a;
    int h = (int)a.dims[1];
    int w = (int)a.dims[2];
    DepthFormat fmt;
    if (a.type == RKNN_TENSOR_FLOAT16) fmt = DepthFormat::F16;
    else if (a.type == RKNN_TENSOR_FLOAT32) fmt = DepthFormat::F32;
    else if (a.type == RKNN_TENSOR_INT8) fmt = DepthFormat::INT8;
    else if (a.type == RKNN_TENSOR_UINT8) fmt = DepthFormat::UINT8;
    else {
      errors.fetch_add(1);
      return;
    }
    double c = 0.0;
    double r = 0.0;
    bool ok = false;
    try {
      ok = dec.decode(eng.out_mems[0]->virt_addr, h, w, fmt, (int)qa.qnt_type, qa.zp, qa.scale,
                      (int)qa.fl, &c, &r);
    } catch (...) {
      ok = false;
    }
    if (!ok) {
      errors.fetch_add(1);
      return;
    }
    convert_ms.push_back(c);
    resize_ms.push_back(r);
    valid_total.fetch_add(dec.last_valid);
  }
};

struct ModelPool {
  std::vector<RKEngine*> engines;
  std::vector<std::thread> threads;
  std::mutex mtx;
  std::condition_variable cv;
  std::deque<int> queue;
  bool stop = false;
  std::vector<std::vector<double>> run_ms;
  std::vector<std::vector<double>> post_ms;
  std::atomic<int> errors{0};
  std::function<void(size_t, RKEngine&, int)> post_fn;
  std::vector<uint64_t>* frame_done_ns = nullptr;

  void start(const std::vector<RKEngine*>& e, const std::vector<uint8_t>& fill_buf,
             bool pin_a55, std::atomic<int>* done_count, std::atomic<int>* done_total,
             std::mutex* done_mtx, std::condition_variable* done_cv,
             std::vector<double>* start_ns, int n_frames,
             std::function<void(size_t, RKEngine&, int)> post = nullptr,
             std::vector<uint64_t>* done_ns = nullptr) {
    engines = e;
    run_ms.assign(engines.size(), {});
    post_ms.assign(engines.size(), {});
    post_fn = std::move(post);
    frame_done_ns = done_ns;
    for (size_t wi = 0; wi < engines.size(); ++wi) {
      threads.emplace_back([this, wi, &fill_buf, pin_a55, done_count, done_total, done_mtx,
                            done_cv, start_ns, n_frames]() {
        if (pin_a55) {
          cpu_set_t set;
          CPU_ZERO(&set);
          // RK3588 A55 little cores are CPUs 0-3; A76 big cores are 4-7.
          CPU_SET((int)wi % 4, &set);
          sched_setaffinity(0, sizeof(set), &set);
        }
        RKEngine* eng = engines[wi];
        while (true) {
          int frame_id = -1;
          {
            std::unique_lock<std::mutex> lk(mtx);
            cv.wait(lk, [&] { return stop || !queue.empty(); });
            if (stop && queue.empty()) return;
            frame_id = queue.front();
            queue.pop_front();
          }
          if (eng->in_mem && !fill_buf.empty()) {
            std::memcpy(eng->in_mem->virt_addr, fill_buf.data(),
                        std::min((size_t)eng->in_mem->size, fill_buf.size()));
          }
          uint64_t t0 = now_ns();
          int ret = eng->run();
          uint64_t t1 = now_ns();
          if (ret != 0) errors.fetch_add(1);
          // touch first output byte to keep the result live
          if (!eng->out_mems.empty() && eng->out_mems[0]->virt_addr) {
            volatile uint8_t v = *(volatile uint8_t*)eng->out_mems[0]->virt_addr;
            (void)v;
          }
          if (post_fn) post_fn(wi, *eng, frame_id);
          uint64_t t2 = now_ns();
          run_ms[wi].push_back((t1 - t0) / 1e6);
          post_ms[wi].push_back((t2 - t1) / 1e6);
          if (frame_done_ns && frame_id >= 0 && frame_id < n_frames) {
            (*frame_done_ns)[frame_id] = t2;
          }
          {
            std::lock_guard<std::mutex> lk(*done_mtx);
            done_count[frame_id].fetch_add(1);
            done_total->fetch_add(1);
            if (start_ns) (*start_ns)[frame_id] = (double)t0;
            done_cv->notify_all();
          }
        }
      });
    }
  }

  void submit(int frame_id) {
    {
      std::lock_guard<std::mutex> lk(mtx);
      queue.push_back(frame_id);
    }
    cv.notify_one();
  }

  void shutdown() {
    {
      std::lock_guard<std::mutex> lk(mtx);
      stop = true;
    }
    cv.notify_all();
    for (auto& t : threads) {
      if (t.joinable()) t.join();
    }
    threads.clear();
  }

  std::vector<double> all_run_ms() const {
    std::vector<double> out;
    for (const auto& v : run_ms) out.insert(out.end(), v.begin(), v.end());
    return out;
  }

  std::vector<double> all_post_ms() const {
    std::vector<double> out;
    for (const auto& v : post_ms) out.insert(out.end(), v.begin(), v.end());
    return out;
  }
};

int mode_info(int argc, char** argv) {
  if (argc < 3) {
    std::fprintf(stderr, "usage: bench_rknn info <model.rknn>\n");
    return 2;
  }
  std::string path = argv[2];
  auto model = read_file(path);
  rknn_context ctx = 0;
  int ret = rknn_init(&ctx, model.data(), model.size(), 0, nullptr);
  if (ret < 0) {
    std::fprintf(stderr, "rknn_init failed: %d\n", ret);
    return 1;
  }
  rknn_sdk_version ver{};
  rknn_query(ctx, RKNN_QUERY_SDK_VERSION, &ver, sizeof(ver));
  rknn_input_output_num io{};
  rknn_query(ctx, RKNN_QUERY_IN_OUT_NUM, &io, sizeof(io));
  rknn_mem_size ms{};
  rknn_query(ctx, RKNN_QUERY_MEM_SIZE, &ms, sizeof(ms));
  std::printf("model=%s size=%zu api=%s drv=%s n_input=%u n_output=%u\n", path.c_str(),
              model.size(), ver.api_version, ver.drv_version, io.n_input, io.n_output);
  for (uint32_t i = 0; i < io.n_input; ++i) {
    rknn_tensor_attr a{};
    a.index = i;
    rknn_query(ctx, RKNN_QUERY_INPUT_ATTR, &a, sizeof(a));
    print_attr("INPUT", a);
    a = rknn_tensor_attr{};
    a.index = i;
    rknn_query(ctx, RKNN_QUERY_NATIVE_INPUT_ATTR, &a, sizeof(a));
    print_attr("NATIVE_INPUT", a);
  }
  for (uint32_t i = 0; i < io.n_output; ++i) {
    rknn_tensor_attr a{};
    a.index = i;
    rknn_query(ctx, RKNN_QUERY_OUTPUT_ATTR, &a, sizeof(a));
    print_attr("OUTPUT", a);
    a = rknn_tensor_attr{};
    a.index = i;
    rknn_query(ctx, RKNN_QUERY_NATIVE_OUTPUT_ATTR, &a, sizeof(a));
    print_attr("NATIVE_OUTPUT", a);
    a = rknn_tensor_attr{};
    a.index = i;
    if (rknn_query(ctx, RKNN_QUERY_NATIVE_NHWC_OUTPUT_ATTR, &a, sizeof(a)) == 0)
      print_attr("NATIVE_NHWC_OUTPUT", a);
  }
  std::printf("mem: weight=%u internal=%u dma_allocated=%llu sram=%u free_sram=%u\n",
              ms.total_weight_size, ms.total_internal_size,
              (unsigned long long)ms.total_dma_allocated_size, ms.total_sram_size,
              ms.free_sram_size);
  rknn_destroy(ctx);
  return 0;
}

int mode_single(int argc, char** argv) {
  Args a = parse_args(argc, argv, 2);
  std::string model_path = a.get("model");
  if (model_path.empty()) {
    std::fprintf(stderr, "single requires --model\n");
    return 2;
  }
  int runs = a.get_int("runs", 100);
  int warmup = a.get_int("warmup", 10);
  int mask = parse_core_mask(a.get("core", "auto"));
  PostMode post = parse_post_mode(a.get("post", "none"));
  int src_w = a.get_int("src-w", 1536);
  int src_h = a.get_int("src-h", 864);
  int depth_post_w = a.get_int("depth-post-w", 0);
  int depth_post_h = a.get_int("depth-post-h", 0);
  auto model = read_file(model_path);
  RKEngine eng;
  if (!eng.init_from_data(model, mask, true)) return 1;
  uint32_t in_h = eng.in_attr.dims[1], in_w = eng.in_attr.dims[2];
  std::vector<uint8_t> img((size_t)in_h * in_w * 3);
  for (size_t i = 0; i < img.size(); ++i) img[i] = (uint8_t)((i * 37 + 11) & 0xff);
  if (a.has("input-file")) {
    auto in = read_file(a.get("input-file"));
    if (in.size() != img.size()) {
      std::fprintf(stderr, "input-file size %zu != model input %zu\n", in.size(), img.size());
      return 2;
    }
    img = std::move(in);
  }
  SegOutInfo si = detect_seg_outputs(eng);
  bool is_seg = si.det_idx >= 0 && si.proto_idx >= 0;
  bool is_depth = !eng.out_attrs.empty() && eng.out_attrs[0].n_dims == 4 &&
                  eng.out_attrs[0].dims[3] == 1;
  bool do_seg = is_seg && (post == PostMode::Seg || post == PostMode::Both);
  bool do_depth = is_depth && (post == PostMode::Depth || post == PostMode::Both);
  yolo26::Letterbox lb{};
  bool lb_valid = false;
  std::unique_ptr<SegPostRunner> seg_runner;
  std::unique_ptr<DepthPostRunner> depth_runner;
  if (do_seg) {
    if (eng.out_attrs[si.det_idx].type != RKNN_TENSOR_FLOAT16 ||
        eng.out_attrs[si.proto_idx].type != RKNN_TENSOR_FLOAT16) {
      std::fprintf(stderr, "--post seg only supports FP16 native outputs\n");
      return 2;
    }
    yolo26::SegPostOptions sp = make_seg_post_options(a, si.nc, si.n_coeff);
    lb = make_letterbox(src_w, src_h, (int)in_w, (int)in_h);
    lb_valid = true;
    seg_runner.reset(new SegPostRunner(si, sp, lb));
  }
  if (do_depth) {
    depth_runner.reset(new DepthPostRunner());
    depth_runner->dec.init(depth_post_w, depth_post_h);
  }
  // warmup
  for (int i = 0; i < warmup; ++i) {
    std::memcpy(eng.in_mem->virt_addr, img.data(), img.size());
    int ret = eng.run();
    if (ret != 0) {
      std::fprintf(stderr, "warmup run failed: %d\n", ret);
      return 1;
    }
    if (seg_runner) seg_runner->run(eng, 0);
    if (depth_runner) depth_runner->run(eng, 0);
  }
  std::vector<double> zc;
  std::vector<double> post_ms;
  std::vector<double> run_plus_post_ms;
  for (int i = 0; i < runs; ++i) {
    std::memcpy(eng.in_mem->virt_addr, img.data(), img.size());
    uint64_t t0 = now_ns();
    int ret = eng.run();
    uint64_t t1 = now_ns();
    if (ret != 0) {
      std::fprintf(stderr, "run failed: %d\n", ret);
      return 1;
    }
    double pt = 0.0;
    if (seg_runner || depth_runner) {
      uint64_t p0 = now_ns();
      if (seg_runner) seg_runner->run(eng, 0);
      if (depth_runner) depth_runner->run(eng, 0);
      uint64_t p1 = now_ns();
      pt = (p1 - p0) / 1e6;
      post_ms.push_back(pt);
      run_plus_post_ms.push_back((t1 - t0) / 1e6 + pt);
    }
    zc.push_back((t1 - t0) / 1e6);
  }
  // standard API path for comparison (inputs_set + run + outputs_get want_float)
  std::vector<double> std_ms;
  std::vector<rknn_output> outs(eng.io.n_output);
  rknn_input si_in{};
  si_in.index = 0;
  si_in.buf = img.data();
  si_in.size = img.size();
  si_in.type = RKNN_TENSOR_UINT8;
  si_in.fmt = RKNN_TENSOR_NHWC;
  si_in.pass_through = 0;
  for (int i = 0; i < warmup; ++i) {
    rknn_inputs_set(eng.ctx, 1, &si_in);
    rknn_run(eng.ctx, nullptr);
    for (uint32_t j = 0; j < eng.io.n_output; ++j) {
      outs[j] = rknn_output{};
      outs[j].index = j;
      outs[j].want_float = 1;
    }
    rknn_outputs_get(eng.ctx, eng.io.n_output, outs.data(), nullptr);
    rknn_outputs_release(eng.ctx, eng.io.n_output, outs.data());
  }
  for (int i = 0; i < runs; ++i) {
    uint64_t t0 = now_ns();
    rknn_inputs_set(eng.ctx, 1, &si_in);
    rknn_run(eng.ctx, nullptr);
    for (uint32_t j = 0; j < eng.io.n_output; ++j) {
      outs[j] = rknn_output{};
      outs[j].index = j;
      outs[j].want_float = 1;
    }
    rknn_outputs_get(eng.ctx, eng.io.n_output, outs.data(), nullptr);
    rknn_outputs_release(eng.ctx, eng.io.n_output, outs.data());
    uint64_t t1 = now_ns();
    std_ms.push_back((t1 - t0) / 1e6);
  }
  Percentiles pz = pct(zc), ps = pct(std_ms), pp = pct(post_ms), prp = pct(run_plus_post_ms);
  long long seg_dets_total = seg_runner ? seg_runner->dets_total.load() : 0;
  long long seg_pixels_total = seg_runner ? seg_runner->mask_pixels_total.load() : 0;
  long long depth_valid_total = depth_runner ? depth_runner->valid_total.load() : 0;
  int post_errors = (seg_runner ? seg_runner->errors.load() : 0) +
                    (depth_runner ? depth_runner->errors.load() : 0);
  std::string json = "{";
  json += "\"schema\":\"bench_rknn/2\",\"schema_version\":2,";
  json += "\"mode\":\"single\",";
  json += "\"model\":\"" + model_path + "\",";
  json += "\"model_sha256\":\"" + sha256_file(model_path) + "\",";
  json += "\"model_bytes\":" + std::to_string(model.size()) + ",";
  json += "\"api_version\":\"" + eng.api_version + "\",";
  json += "\"drv_version\":\"" + eng.drv_version + "\",";
  json += "\"core_mask\":" + std::to_string(mask) + ",";
  json += "\"input_dims\":[" + std::to_string(in_h) + "," + std::to_string(in_w) + ",3],";
  json += "\"input_file\":\"" + a.get("input-file", "") + "\",";
  json += "\"post\":\"" + std::string(post_mode_name(post)) + "\",";
  json += "\"post_configured\":" + std::string((do_seg || do_depth) ? "true" : "false") + ",";
  if (lb_valid) {
    json += "\"seg_letterbox\":{\"src_w\":" + std::to_string(src_w) +
            ",\"src_h\":" + std::to_string(src_h) + ",\"new_w\":" + std::to_string(lb.new_w) +
            ",\"new_h\":" + std::to_string(lb.new_h) + ",\"pad_l\":" + std::to_string(lb.pad_l) +
            ",\"pad_t\":" + std::to_string(lb.pad_t) + "},";
  }
  json += "\"depth_post_size\":[" + std::to_string(depth_post_w) + "," +
          std::to_string(depth_post_h) + "],";
  json += "\"post_ms\":" + pct_json(pp) + ",";
  json += "\"run_plus_post_ms\":" + pct_json(prp) + ",";
  json += "\"post_meta\":{\"seg_dets_total\":" + std::to_string(seg_dets_total) +
          ",\"seg_mask_pixels_total\":" + std::to_string(seg_pixels_total) +
          ",\"depth_valid_total\":" + std::to_string(depth_valid_total) +
          ",\"errors\":" + std::to_string(post_errors) + "},";
  json += "\"outputs\":[";
  for (size_t i = 0; i < eng.out_attrs.size(); ++i) {
    if (i) json += ",";
    json += attr_json(eng.out_attrs[i]);
  }
  json += "],";
  json += "\"mem\":{\"weight\":" + std::to_string(eng.mem_size.total_weight_size) +
          ",\"internal\":" + std::to_string(eng.mem_size.total_internal_size) +
          ",\"dma_allocated\":" + std::to_string(eng.mem_size.total_dma_allocated_size) + "},";
  json += "\"rss_kb\":" + std::to_string(read_rss_kb("VmRSS:")) + ",";
  json += "\"hwm_kb\":" + std::to_string(read_rss_kb("VmHWM:")) + ",";
  Thermal th = read_thermal();
  char tbuf[128];
  std::snprintf(tbuf, sizeof(tbuf), "\"temp_npu_c\":%.1f,\"temp_max_c\":%.1f,", th.npu_c, th.max_c);
  json += tbuf;
  json += "\"zero_copy_run_ms\":" + pct_json(pz) + ",";
  json += "\"std_api_ms\":" + pct_json(ps);
  json += "}";
  std::printf("%s\n", json.c_str());
  if (a.has("json")) {
    std::ofstream f(a.get("json"));
    f << json << "\n";
  }
  eng.release();
  return 0;
}

int mode_mem(int argc, char** argv) {
  Args a = parse_args(argc, argv, 2);
  std::string seg_path = a.get("seg-model");
  std::string depth_path = a.get("depth-model");
  if (seg_path.empty() || depth_path.empty()) {
    std::fprintf(stderr, "mem requires --seg-model and --depth-model\n");
    return 2;
  }
  int seg_n = a.get_int("seg-ctx", 2);
  int depth_n = a.get_int("depth-ctx", 2);
  bool use_dup = a.get_int("dup", 1) != 0;
  std::vector<int> seg_cores = parse_cores(a.get("seg-cores", "0,1"));
  std::vector<int> depth_cores = parse_cores(a.get("depth-cores", "2,0"));
  auto seg_model = read_file(seg_path);
  auto depth_model = read_file(depth_path);
  long rss0 = read_rss_kb("VmRSS:");
  long hwm0 = read_rss_kb("VmHWM:");
  std::vector<RKEngine*> segs, depths;
  for (int i = 0; i < seg_n; ++i) {
    auto* e = new RKEngine();
    int mask = i < (int)seg_cores.size() ? seg_cores[i] : seg_cores.back();
    bool ok = (i == 0 || !use_dup) ? e->init_from_data(seg_model, mask, true)
                                   : e->dup_from(*segs[0], mask, true);
    if (!ok) {
      if (use_dup && i > 0) {
        std::fprintf(stderr, "dup seg %d failed, falling back to init\n", i);
        ok = e->init_from_data(seg_model, mask, true);
      }
      if (!ok) return 1;
    }
    segs.push_back(e);
  }
  for (int i = 0; i < depth_n; ++i) {
    auto* e = new RKEngine();
    int mask = i < (int)depth_cores.size() ? depth_cores[i] : depth_cores.back();
    bool ok = (i == 0 || !use_dup) ? e->init_from_data(depth_model, mask, true)
                                   : e->dup_from(*depths[0], mask, true);
    if (!ok) {
      if (use_dup && i > 0) {
        std::fprintf(stderr, "dup depth %d failed, falling back to init\n", i);
        ok = e->init_from_data(depth_model, mask, true);
      }
      if (!ok) return 1;
    }
    depths.push_back(e);
  }
  long rss1 = read_rss_kb("VmRSS:");
  long hwm1 = read_rss_kb("VmHWM:");
  auto sum_mem = [](const std::vector<RKEngine*>& v, bool weight) {
    uint64_t s = 0;
    for (auto* e : v) s += weight ? e->mem_size.total_weight_size : e->mem_size.total_internal_size;
    return s;
  };
  auto sum_dma = [](const std::vector<RKEngine*>& v) {
    uint64_t s = 0;
    for (auto* e : v) s += e->mem_size.total_dma_allocated_size;
    return s;
  };
  std::string json = "{";
  json += "\"schema\":\"bench_rknn/2\",\"schema_version\":2,";
  json += "\"mode\":\"mem\",";
  json += "\"seg_model\":\"" + seg_path + "\",";
  json += "\"seg_model_sha256\":\"" + sha256_file(seg_path) + "\",";
  json += "\"seg_model_bytes\":" + std::to_string(seg_model.size()) + ",";
  json += "\"depth_model\":\"" + depth_path + "\",";
  json += "\"depth_model_sha256\":\"" + sha256_file(depth_path) + "\",";
  json += "\"depth_model_bytes\":" + std::to_string(depth_model.size()) + ",";
  json += "\"seg_ctx\":" + std::to_string(seg_n) + ",\"depth_ctx\":" + std::to_string(depth_n) + ",";
  json += "\"dup\":" + std::to_string(use_dup ? 1 : 0) + ",";
  json += "\"seg_cores\":[";
  for (size_t i = 0; i < seg_cores.size(); ++i) json += (i ? "," : "") + std::to_string(seg_cores[i]);
  json += "],\"depth_cores\":[";
  for (size_t i = 0; i < depth_cores.size(); ++i)
    json += (i ? "," : "") + std::to_string(depth_cores[i]);
  json += "],";
  json += "\"seg_mem_per_ctx\":{\"weight\":" + std::to_string(segs[0]->mem_size.total_weight_size) +
          ",\"internal\":" + std::to_string(segs[0]->mem_size.total_internal_size) +
          ",\"dma_allocated\":" + std::to_string(segs[0]->mem_size.total_dma_allocated_size) + "},";
  json += "\"depth_mem_per_ctx\":{\"weight\":" + std::to_string(depths[0]->mem_size.total_weight_size) +
          ",\"internal\":" + std::to_string(depths[0]->mem_size.total_internal_size) +
          ",\"dma_allocated\":" + std::to_string(depths[0]->mem_size.total_dma_allocated_size) + "},";
  json += "\"seg_weight_sum\":" + std::to_string(sum_mem(segs, true)) + ",";
  json += "\"depth_weight_sum\":" + std::to_string(sum_mem(depths, true)) + ",";
  json += "\"seg_internal_sum\":" + std::to_string(sum_mem(segs, false)) + ",";
  json += "\"depth_internal_sum\":" + std::to_string(sum_mem(depths, false)) + ",";
  json += "\"seg_dma_sum\":" + std::to_string(sum_dma(segs)) + ",";
  json += "\"depth_dma_sum\":" + std::to_string(sum_dma(depths)) + ",";
  json += "\"rss_before_kb\":" + std::to_string(rss0) + ",\"rss_after_kb\":" + std::to_string(rss1) + ",";
  json += "\"hwm_before_kb\":" + std::to_string(hwm0) + ",\"hwm_after_kb\":" + std::to_string(hwm1) + ",";
  json += "\"rss_delta_kb\":" + std::to_string(rss1 - rss0) + ",";
  json += "\"hwm_delta_kb\":" + std::to_string(hwm1 - hwm0);
  json += "}";
  std::printf("%s\n", json.c_str());
  if (a.has("json")) {
    std::ofstream f(a.get("json"));
    f << json << "\n";
  }
  for (auto* e : segs) {
    e->release();
    delete e;
  }
  for (auto* e : depths) {
    e->release();
    delete e;
  }
  return 0;
}

int mode_pool(int argc, char** argv) {
  Args a = parse_args(argc, argv, 2);
  std::string seg_path = a.get("seg-model");
  std::string depth_path = a.get("depth-model");
  if (seg_path.empty()) {
    std::fprintf(stderr, "pool requires --seg-model (and optional --depth-model)\n");
    return 2;
  }
  bool dual = !depth_path.empty();
  int seg_n = a.get_int("seg-ctx", 2);
  int depth_n = dual ? a.get_int("depth-ctx", 2) : 0;
  bool use_dup = a.get_int("dup", 1) != 0;
  double fps = a.get_double("fps", 10.0);
  double seconds = a.get_double("seconds", 10.0);
  int window = a.get_int("window", 4);
  bool pin_a55 = a.get_int("pin-a55", 0) != 0;
  std::vector<int> seg_cores = parse_cores(a.get("seg-cores", "0,1"));
  std::vector<int> depth_cores = parse_cores(a.get("depth-cores", "2,0"));
  PostMode post = parse_post_mode(a.get("post", "none"));
  bool want_seg_post = (post == PostMode::Seg || post == PostMode::Both);
  bool want_depth_post = (post == PostMode::Depth || post == PostMode::Both);
  int src_w = a.get_int("src-w", 1536);
  int src_h = a.get_int("src-h", 864);
  int depth_post_w = a.get_int("depth-post-w", 0);
  int depth_post_h = a.get_int("depth-post-h", 0);
  int monitor_hz = a.get_int("monitor-hz", 1);
  if (use_dup && (want_seg_post || want_depth_post)) {
    std::fprintf(stderr,
                 "WARNING: --dup 1 with --post: RKNN 2.3.2 rknn_dup_context native seg outputs were "
                 "observed not written on duplicated contexts (half of the post results empty); "
                 "use --dup 0 for correct post results.\n");
  }
  auto seg_model = read_file(seg_path);
  std::vector<uint8_t> depth_model;
  if (dual) depth_model = read_file(depth_path);
  Thermal th0 = read_thermal();
  long rss0 = read_rss_kb("VmRSS:");
  long hwm0 = read_rss_kb("VmHWM:");

  std::vector<RKEngine*> segs, depths;
  for (int i = 0; i < seg_n; ++i) {
    auto* e = new RKEngine();
    int mask = i < (int)seg_cores.size() ? seg_cores[i] : seg_cores.back();
    bool ok = (i == 0 || !use_dup) ? e->init_from_data(seg_model, mask, true)
                                   : e->dup_from(*segs[0], mask, true);
    if (!ok) {
      if (use_dup && i > 0) ok = e->init_from_data(seg_model, mask, true);
      if (!ok) return 1;
    }
    segs.push_back(e);
  }
  for (int i = 0; i < depth_n; ++i) {
    auto* e = new RKEngine();
    int mask = i < (int)depth_cores.size() ? depth_cores[i] : depth_cores.back();
    bool ok = (i == 0 || !use_dup) ? e->init_from_data(depth_model, mask, true)
                                   : e->dup_from(*depths[0], mask, true);
    if (!ok) {
      if (use_dup && i > 0) ok = e->init_from_data(depth_model, mask, true);
      if (!ok) return 1;
    }
    depths.push_back(e);
  }

  // Postprocess runners (one decoder scratch per worker context).
  SegOutInfo seg_info = detect_seg_outputs(*segs[0]);
  yolo26::Letterbox seg_lb{};
  bool seg_lb_valid = false;
  bool seg_post = false;
  yolo26::SegPostOptions seg_post_opt;
  std::vector<std::unique_ptr<SegPostRunner>> seg_runners(seg_n);
  if (want_seg_post) {
    if (seg_info.det_idx < 0 || seg_info.proto_idx < 0) {
      std::fprintf(stderr,
                   "--post seg requested but the seg model has no single 3D detections + 32-channel "
                   "proto outputs (split-head INT8 exports are not supported by seg_decode)\n");
      return 2;
    }
    if (segs[0]->out_attrs[seg_info.det_idx].type != RKNN_TENSOR_FLOAT16 ||
        segs[0]->out_attrs[seg_info.proto_idx].type != RKNN_TENSOR_FLOAT16) {
      std::fprintf(stderr, "--post seg only supports FP16 native outputs\n");
      return 2;
    }
    yolo26::SegPostOptions sp = make_seg_post_options(a, seg_info.nc, seg_info.n_coeff);
    seg_post_opt = sp;
    seg_lb = make_letterbox(src_w, src_h, (int)segs[0]->in_attr.dims[2],
                            (int)segs[0]->in_attr.dims[1]);
    seg_lb_valid = true;
    for (int i = 0; i < seg_n; ++i) {
      seg_runners[i].reset(new SegPostRunner(seg_info, sp, seg_lb));
    }
    seg_post = true;
  }
  bool depth_post = false;
  std::vector<std::unique_ptr<DepthPostRunner>> depth_runners(depth_n);
  if (want_depth_post && dual) {
    for (int i = 0; i < depth_n; ++i) {
      depth_runners[i].reset(new DepthPostRunner());
      depth_runners[i]->dec.init(depth_post_w, depth_post_h);
    }
    depth_post = true;
  }
  std::function<void(size_t, RKEngine&, int)> seg_post_fn;
  if (seg_post) {
    seg_post_fn = [&seg_runners](size_t wi, RKEngine& eng, int fid) {
      if (wi < seg_runners.size() && seg_runners[wi]) seg_runners[wi]->run(eng, fid);
    };
  }
  std::function<void(size_t, RKEngine&, int)> depth_post_fn;
  if (depth_post) {
    depth_post_fn = [&depth_runners](size_t wi, RKEngine& eng, int fid) {
      if (wi < depth_runners.size() && depth_runners[wi]) depth_runners[wi]->run(eng, fid);
    };
  }

  // Input buffers (UINT8 RGB): real frame files when supplied, otherwise synthetic.
  std::vector<uint8_t> seg_fill(segs[0]->in_mem->size), depth_fill;
  if (a.has("seg-input-file")) {
    auto in = read_file(a.get("seg-input-file"));
    if (in.size() != seg_fill.size()) {
      std::fprintf(stderr, "seg-input-file size %zu != %zu\n", in.size(), seg_fill.size());
      return 2;
    }
    seg_fill = std::move(in);
  } else {
    for (size_t i = 0; i < seg_fill.size(); ++i) seg_fill[i] = (uint8_t)((i * 31 + 7) & 0xff);
  }
  if (dual) {
    depth_fill.resize(depths[0]->in_mem->size);
    if (a.has("depth-input-file")) {
      auto in = read_file(a.get("depth-input-file"));
      if (in.size() != depth_fill.size()) {
        std::fprintf(stderr, "depth-input-file size %zu != %zu\n", in.size(), depth_fill.size());
        return 2;
      }
      depth_fill = std::move(in);
    } else {
      for (size_t i = 0; i < depth_fill.size(); ++i) depth_fill[i] = (uint8_t)((i * 17 + 3) & 0xff);
    }
  }

  int max_frames = fps > 0 ? (int)std::ceil(seconds * fps) + 64 : 200000;
  std::vector<std::atomic<int>> done_count(max_frames);
  for (auto& d : done_count) d.store(0);
  std::vector<double> start_ns(max_frames, 0.0);
  std::vector<uint64_t> seg_done_ns(max_frames, 0);
  std::vector<uint64_t> depth_done_ns(max_frames, 0);
  std::mutex done_mtx;
  std::condition_variable done_cv;
  std::atomic<int> done_total{0};
  int need_done = dual ? 2 : 1;
  ModelPool seg_pool, depth_pool;
  seg_pool.start(segs, seg_fill, pin_a55, done_count.data(), &done_total, &done_mtx, &done_cv,
                 &start_ns, max_frames, seg_post_fn, &seg_done_ns);
  if (dual) {
    depth_pool.start(depths, depth_fill, pin_a55, done_count.data(), &done_total, &done_mtx,
                     &done_cv, &start_ns, max_frames, depth_post_fn, &depth_done_ns);
  }

  struct Sample {
    double t_s = 0.0;
    long rss_kb = -1;
    long hwm_kb = -1;
    double temp_npu_c = -1.0;
    double temp_max_c = -1.0;
    long long npu_freq_hz = -1;
    int submitted = 0;
    int completed = 0;
  };
  std::vector<Sample> samples;
  std::mutex samples_mtx;
  std::atomic<int> submitted_a{0};
  std::atomic<int> completed_a{0};
  auto take_sample = [&](double t_s) {
    Sample s;
    s.t_s = t_s;
    s.rss_kb = read_rss_kb("VmRSS:");
    s.hwm_kb = read_rss_kb("VmHWM:");
    Thermal t = read_thermal();
    s.temp_npu_c = t.npu_c;
    s.temp_max_c = t.max_c;
    s.npu_freq_hz = std::atoll(read_sys("/sys/class/devfreq/fdab0000.npu/cur_freq").c_str());
    s.submitted = submitted_a.load();
    s.completed = completed_a.load();
    std::lock_guard<std::mutex> lk(samples_mtx);
    samples.push_back(s);
  };

  std::vector<double> latencies;
  std::vector<double> submit_times;
  std::vector<uint64_t> submit_ns;
  int submitted = 0, completed = 0, dropped = 0;
  double run_start_ms = now_ms();
  int next_join = 0;
  double next_submit_ms = run_start_ms;
  double end_ms = run_start_ms + seconds * 1000.0;
  take_sample(0.0);
  std::atomic<bool> stop_sampler{false};
  std::atomic<double> temp_max{th0.max_c};
  std::atomic<double> npu_temp_max{th0.npu_c};
  std::thread sampler([&]() {
    double next_sample_ms = run_start_ms + (monitor_hz > 0 ? 1000.0 / monitor_hz : 1e18);
    while (!stop_sampler.load()) {
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
      Thermal t = read_thermal();
      if (t.max_c > temp_max.load()) temp_max.store(t.max_c);
      if (t.npu_c > npu_temp_max.load()) npu_temp_max.store(t.npu_c);
      if (monitor_hz > 0) {
        double now = now_ms();
        if (now >= next_sample_ms) {
          take_sample((now - run_start_ms) / 1000.0);
          next_sample_ms += 1000.0 / monitor_hz;
        }
      }
    }
  });
  while (true) {
    double now = now_ms();
    if (now >= end_ms) break;
    // submit at target fps (or as fast as possible when fps<=0)
    if (fps > 0) {
      while (now >= next_submit_ms && next_submit_ms < end_ms) {
        if (submitted - next_join < window) {
          uint64_t sn = now_ns();
          int fid = submitted++;
          seg_pool.submit(fid);
          if (dual) depth_pool.submit(fid);
          submit_times.push_back(sn / 1e6);
          submit_ns.push_back(sn);
          submitted_a.store(submitted);
        } else {
          dropped++;
        }
        next_submit_ms += 1000.0 / fps;
        now = now_ms();
      }
      std::this_thread::sleep_for(std::chrono::microseconds(200));
    } else {
      while (submitted - next_join < window) {
        uint64_t sn = now_ns();
        int fid = submitted++;
        seg_pool.submit(fid);
        if (dual) depth_pool.submit(fid);
        submit_times.push_back(sn / 1e6);
        submit_ns.push_back(sn);
        submitted_a.store(submitted);
      }
      std::this_thread::sleep_for(std::chrono::microseconds(100));
    }
    // join in frame order
    while (next_join < submitted) {
      int d = done_count[next_join].load();
      if (d < need_done) break;
      uint64_t t = now_ns();
      latencies.push_back((t - submit_ns[next_join]) / 1e6);
      next_join++;
      completed++;
      completed_a.store(completed);
    }
  }
  // drain remaining in-flight frames
  int drain_timeouts = 0;
  while (next_join < submitted) {
    std::unique_lock<std::mutex> lk(done_mtx);
    bool ok = done_cv.wait_for(lk, std::chrono::seconds(10),
                               [&] { return done_count[next_join].load() >= need_done; });
    if (!ok) drain_timeouts++;
    uint64_t t = now_ns();
    latencies.push_back((t - submit_ns[next_join]) / 1e6);
    next_join++;
    completed++;
    completed_a.store(completed);
  }
  double elapsed_ms = now_ms() - run_start_ms;
  stop_sampler.store(true);
  sampler.join();
  take_sample(elapsed_ms / 1000.0);
  seg_pool.shutdown();
  if (dual) depth_pool.shutdown();
  Thermal th1 = read_thermal();
  long rss1 = read_rss_kb("VmRSS:");
  long hwm1 = read_rss_kb("VmHWM:");
  Percentiles pl = pct(latencies);
  Percentiles ps = pct(seg_pool.all_run_ms());
  Percentiles pd = pct(depth_pool.all_run_ms());
  if (!dual) pd = Percentiles{};
  std::vector<double> seg_frame_ms, depth_frame_ms, pair_max_ms;
  int missing_frame_times = 0;
  for (int i = 0; i < next_join; ++i) {
    uint64_t sdone = seg_done_ns[i];
    uint64_t ddone = dual ? depth_done_ns[i] : sdone;
    if (!sdone || !ddone) {
      missing_frame_times++;
      continue;
    }
    double s = (sdone - submit_ns[i]) / 1e6;
    double d = dual ? (ddone - submit_ns[i]) / 1e6 : s;
    seg_frame_ms.push_back(s);
    if (dual) depth_frame_ms.push_back(d);
    pair_max_ms.push_back(std::max(s, d));
  }
  Percentiles psegf = pct(seg_frame_ms);
  Percentiles pdepthf = pct(depth_frame_ms);
  Percentiles ppair = pct(pair_max_ms);
  std::vector<double> seg_post_ms = seg_post ? seg_pool.all_post_ms() : std::vector<double>{};
  std::vector<double> depth_post_ms = depth_post ? depth_pool.all_post_ms() : std::vector<double>{};
  Percentiles psegpost = pct(seg_post_ms);
  Percentiles pdepthpost = pct(depth_post_ms);
  std::vector<double> depth_convert_ms, depth_resize_ms;
  long long depth_valid_total = 0;
  for (auto& r : depth_runners) {
    if (!r) continue;
    depth_convert_ms.insert(depth_convert_ms.end(), r->convert_ms.begin(), r->convert_ms.end());
    depth_resize_ms.insert(depth_resize_ms.end(), r->resize_ms.begin(), r->resize_ms.end());
    depth_valid_total += r->valid_total.load();
  }
  Percentiles pdconvert = pct(depth_convert_ms);
  Percentiles pdresize = pct(depth_resize_ms);
  long long seg_dets_total = 0;
  long long seg_pixels_total = 0;
  int post_errors = 0;
  for (auto& r : seg_runners) {
    if (!r) continue;
    seg_dets_total += r->dets_total.load();
    seg_pixels_total += r->mask_pixels_total.load();
    post_errors += r->errors.load();
  }
  for (auto& r : depth_runners) {
    if (r) post_errors += r->errors.load();
  }

  std::string json = "{";
  json += "\"schema\":\"bench_rknn/2\",\"schema_version\":2,";
  json += "\"mode\":\"pool\",";
  json += "\"seg_model\":\"" + seg_path + "\",";
  json += "\"seg_model_sha256\":\"" + sha256_file(seg_path) + "\",";
  json += "\"seg_model_bytes\":" + std::to_string(seg_model.size()) + ",";
  if (dual) {
    json += "\"depth_model\":\"" + depth_path + "\",";
    json += "\"depth_model_sha256\":\"" + sha256_file(depth_path) + "\",";
    json += "\"depth_model_bytes\":" + std::to_string(depth_model.size()) + ",";
  }
  json += "\"api_version\":\"" + segs[0]->api_version + "\",";
  json += "\"drv_version\":\"" + segs[0]->drv_version + "\",";
  json += "\"seg_ctx\":" + std::to_string(seg_n) + ",\"depth_ctx\":" + std::to_string(depth_n) + ",";
  json += "\"dup\":" + std::to_string(use_dup ? 1 : 0) + ",";
  json += "\"dup_post_warning\":" +
          std::string((use_dup && (want_seg_post || want_depth_post)) ? "true" : "false") + ",";
  json += "\"seg_cores\":[";
  for (size_t i = 0; i < seg_cores.size(); ++i) json += (i ? "," : "") + std::to_string(seg_cores[i]);
  json += "],\"depth_cores\":[";
  for (size_t i = 0; i < depth_cores.size(); ++i)
    json += (i ? "," : "") + std::to_string(depth_cores[i]);
  json += "],";
  json += "\"post\":\"" + std::string(post_mode_name(post)) + "\",";
  json += "\"post_seg\":" + std::string(seg_post ? "true" : "false") + ",";
  json += "\"post_depth\":" + std::string(depth_post ? "true" : "false") + ",";
  json += "\"seg_post_opt\":{\"mask_mode\":\"" +
          std::string(seg_mask_mode_name(seg_post_opt.mask_mode)) + "\",\"threads\":" +
          std::to_string(seg_post_opt.threads) + ",\"affinity\":\"" +
          seg_affinity_name(seg_post_opt.worker_affinity) + "\",\"simd\":" +
          std::string(seg_post_opt.simd ? "true" : "false") + ",\"fast_bilinear\":" +
          std::string(seg_post_opt.fast_bilinear ? "true" : "false") +
          ",\"reuse_output\":" + std::string(seg_post_opt.reuse_output ? "true" : "false") +
          "},";
  json += "\"src_w\":" + std::to_string(src_w) + ",\"src_h\":" + std::to_string(src_h) + ",";
  if (seg_lb_valid) {
    json += "\"seg_letterbox\":{\"new_w\":" + std::to_string(seg_lb.new_w) +
            ",\"new_h\":" + std::to_string(seg_lb.new_h) + ",\"pad_l\":" +
            std::to_string(seg_lb.pad_l) + ",\"pad_t\":" + std::to_string(seg_lb.pad_t) + "},";
  }
  json += "\"depth_post_size\":[" + std::to_string(depth_post_w) + "," +
          std::to_string(depth_post_h) + "],";
  json += "\"seg_input_file\":\"" + a.get("seg-input-file", "") + "\",";
  json += "\"depth_input_file\":\"" + a.get("depth-input-file", "") + "\",";
  json += "\"fps_target\":" + std::to_string(fps) + ",";
  json += "\"seconds\":" + std::to_string(seconds) + ",";
  json += "\"window\":" + std::to_string(window) + ",";
  json += "\"monitor_hz\":" + std::to_string(monitor_hz) + ",";
  json += "\"submitted\":" + std::to_string(submitted) + ",";
  json += "\"completed\":" + std::to_string(completed) + ",";
  json += "\"dropped\":" + std::to_string(dropped) + ",";
  json += "\"drain_timeouts\":" + std::to_string(drain_timeouts) + ",";
  json += "\"missing_frame_times\":" + std::to_string(missing_frame_times) + ",";
  json += "\"fps_actual\":" + std::to_string(completed / (elapsed_ms / 1000.0)) + ",";
  json += "\"errors\":" + std::to_string(seg_pool.errors.load() + depth_pool.errors.load()) + ",";
  json += "\"e2e_ms\":" + pct_json(pl) + ",";
  json += "\"pair_max_ms\":" + pct_json(ppair) + ",";
  json += "\"seg_frame_ms\":" + pct_json(psegf) + ",";
  json += "\"depth_frame_ms\":" + pct_json(pdepthf) + ",";
  json += "\"seg_run_ms\":" + pct_json(ps) + ",";
  json += "\"depth_run_ms\":" + pct_json(pd) + ",";
  json += "\"seg_post_ms\":" + pct_json(psegpost) + ",";
  json += "\"depth_post_ms\":" + pct_json(pdepthpost) + ",";
  json += "\"depth_post_convert_ms\":" + pct_json(pdconvert) + ",";
  json += "\"depth_post_resize_ms\":" + pct_json(pdresize) + ",";
  if (dual) {
    json += "\"depth_output\":" + attr_json(depths[0]->out_attrs[0]) + ",";
  }
  json += "\"post_meta\":{\"seg_dets_total\":" + std::to_string(seg_dets_total) +
          ",\"seg_mask_pixels_total\":" + std::to_string(seg_pixels_total) +
          ",\"depth_valid_total\":" + std::to_string(depth_valid_total) +
          ",\"post_errors\":" + std::to_string(post_errors) + "},";
  json += "\"temp_npu_start_c\":" + std::to_string(th0.npu_c) + ",";
  json += "\"temp_npu_max_c\":" + std::to_string(npu_temp_max.load()) + ",";
  json += "\"temp_max_start_c\":" + std::to_string(th0.max_c) + ",";
  json += "\"temp_max_c\":" + std::to_string(temp_max.load()) + ",";
  json += "\"temp_npu_end_c\":" + std::to_string(th1.npu_c) + ",";
  json += "\"rss_before_kb\":" + std::to_string(rss0) + ",\"rss_after_kb\":" + std::to_string(rss1) + ",";
  json += "\"hwm_kb\":" + std::to_string(hwm1) + ",";
  json += "\"npu_freq_hz\":\"" + read_sys("/sys/class/devfreq/fdab0000.npu/cur_freq") + "\",";
  json += "\"monitor\":{\"hz\":" + std::to_string(monitor_hz) + ",\"samples\":[";
  {
    std::lock_guard<std::mutex> lk(samples_mtx);
    char sbuf[320];
    for (size_t i = 0; i < samples.size(); ++i) {
      if (i) json += ",";
      const Sample& s = samples[i];
      std::snprintf(sbuf, sizeof(sbuf),
                    "{\"t_s\":%.2f,\"rss_kb\":%ld,\"hwm_kb\":%ld,\"temp_npu_c\":%.2f,"
                    "\"temp_max_c\":%.2f,\"npu_freq_hz\":%lld,\"submitted\":%d,\"completed\":%d}",
                    s.t_s, s.rss_kb, s.hwm_kb, s.temp_npu_c, s.temp_max_c, s.npu_freq_hz,
                    s.submitted, s.completed);
      json += sbuf;
    }
  }
  json += "]}";
  json += "}";
  std::printf("%s\n", json.c_str());
  if (a.has("json")) {
    std::ofstream f(a.get("json"));
    f << json << "\n";
  }
  for (auto* e : segs) {
    e->release();
    delete e;
  }
  for (auto* e : depths) {
    e->release();
    delete e;
  }
  return 0;
}

int mode_batch(int argc, char** argv) {
  Args a = parse_args(argc, argv, 2);
  std::string model_path = a.get("model");
  if (model_path.empty()) {
    std::fprintf(stderr, "batch requires --model\n");
    return 2;
  }
  int batch = a.get_int("batch", 1);
  if (batch < 1 || batch > 8) {
    std::fprintf(stderr, "batch must be 1..8\n");
    return 2;
  }
  double seconds = a.get_double("seconds", 5.0);
  int warmup_waves = a.get_int("warmup", 2);
  std::vector<int> cores = parse_cores(a.get("cores", "auto"));
  auto model = read_file(model_path);
  std::vector<RKEngine*> engines;
  for (int i = 0; i < batch; ++i) {
    auto* e = new RKEngine();
    int mask = i < (int)cores.size() ? cores[i] : cores.back();
    bool ok = (i == 0) ? e->init_from_data(model, mask, true)
                       : e->dup_from(*engines[0], mask, true);
    if (!ok) {
      if (i > 0) ok = e->init_from_data(model, mask, true);
      if (!ok) return 1;
    }
    engines.push_back(e);
  }
  std::vector<uint8_t> fill(engines[0]->in_mem->size);
  if (a.has("input-file")) {
    auto in = read_file(a.get("input-file"));
    if (in.size() != fill.size()) {
      std::fprintf(stderr, "input-file size %zu != %zu\n", in.size(), fill.size());
      return 2;
    }
    fill = std::move(in);
  } else {
    for (size_t i = 0; i < fill.size(); ++i) fill[i] = (uint8_t)((i * 29 + 5) & 0xff);
  }
  Thermal th0 = read_thermal();
  long rss0 = read_rss_kb("VmRSS:");
  long hwm0 = read_rss_kb("VmHWM:");
  int max_frames = 200000;
  std::vector<std::atomic<int>> done_count(max_frames);
  for (auto& d : done_count) d.store(0);
  std::vector<double> start_ns(max_frames, 0.0);
  std::mutex done_mtx;
  std::condition_variable done_cv;
  std::atomic<int> done_total{0};
  ModelPool pool;
  pool.start(engines, fill, false, done_count.data(), &done_total, &done_mtx, &done_cv, &start_ns,
             max_frames);
  int frames = 0;
  int wave_timeouts = 0;
  auto run_wave = [&]() -> double {
    int base = frames;
    uint64_t t0 = now_ns();
    for (int j = 0; j < batch; ++j) pool.submit(base + j);
    {
      std::unique_lock<std::mutex> lk(done_mtx);
      bool ok = done_cv.wait_for(lk, std::chrono::seconds(30), [&] {
        for (int j = 0; j < batch; ++j) {
          if (done_count[base + j].load() < 1) return false;
        }
        return true;
      });
      if (!ok) wave_timeouts++;
    }
    uint64_t t1 = now_ns();
    frames += batch;
    return (t1 - t0) / 1e6;
  };
  for (int w = 0; w < warmup_waves; ++w) run_wave();
  int warm_frames = frames;
  for (auto& v : pool.run_ms) v.clear();
  std::vector<double> wave_ms;
  int waves = 0;
  double timed_start_ms = now_ms();
  while (true) {
    double wms = run_wave();
    wave_ms.push_back(wms);
    waves++;
    if ((now_ms() - timed_start_ms) / 1000.0 >= seconds) break;
  }
  double elapsed_ms = now_ms() - timed_start_ms;
  pool.shutdown();
  Thermal th1 = read_thermal();
  long rss1 = read_rss_kb("VmRSS:");
  long hwm1 = read_rss_kb("VmHWM:");
  int timed_frames = frames - warm_frames;
  double fps = timed_frames / (elapsed_ms / 1000.0);
  Percentiles pw = pct(wave_ms);
  Percentiles pr = pct(pool.all_run_ms());
  std::string json = "{";
  json += "\"schema\":\"bench_rknn/2\",\"schema_version\":2,";
  json += "\"mode\":\"batch\",";
  json += "\"model\":\"" + model_path + "\",";
  json += "\"model_sha256\":\"" + sha256_file(model_path) + "\",";
  json += "\"model_bytes\":" + std::to_string(model.size()) + ",";
  json += "\"api_version\":\"" + engines[0]->api_version + "\",";
  json += "\"drv_version\":\"" + engines[0]->drv_version + "\",";
  json += "\"batch\":" + std::to_string(batch) + ",";
  json += "\"batch_kind\":\"context_parallel_wave\",";
  json += "\"note\":\"RKNN 2.3.2 has no batch-dim API; batch N = N contexts, N frames per wave\",";
  json += "\"cores\":[";
  for (size_t i = 0; i < cores.size(); ++i) json += (i ? "," : "") + std::to_string(cores[i]);
  json += "],";
  json += "\"seconds\":" + std::to_string(seconds) + ",";
  json += "\"warmup_waves\":" + std::to_string(warmup_waves) + ",";
  json += "\"waves\":" + std::to_string(waves) + ",";
  json += "\"frames\":" + std::to_string(timed_frames) + ",";
  json += "\"elapsed_ms\":" + std::to_string(elapsed_ms) + ",";
  json += "\"fps\":" + std::to_string(fps) + ",";
  json += "\"per_frame_ms\":" + std::to_string(elapsed_ms / std::max(1, timed_frames)) + ",";
  json += "\"wave_ms\":" + pct_json(pw) + ",";
  json += "\"run_ms\":" + pct_json(pr) + ",";
  json += "\"errors\":" + std::to_string(pool.errors.load()) + ",";
  json += "\"wave_timeouts\":" + std::to_string(wave_timeouts) + ",";
  json += "\"rss_before_kb\":" + std::to_string(rss0) + ",\"rss_after_kb\":" + std::to_string(rss1) + ",";
  json += "\"hwm_kb\":" + std::to_string(hwm1) + ",";
  json += "\"temp_npu_start_c\":" + std::to_string(th0.npu_c) + ",";
  json += "\"temp_npu_end_c\":" + std::to_string(th1.npu_c) + ",";
  json += "\"temp_max_end_c\":" + std::to_string(th1.max_c) + ",";
  json += "\"npu_freq_hz\":\"" + read_sys("/sys/class/devfreq/fdab0000.npu/cur_freq") + "\"";
  json += "}";
  std::printf("%s\n", json.c_str());
  if (a.has("json")) {
    std::ofstream f(a.get("json"));
    f << json << "\n";
  }
  for (auto* e : engines) {
    e->release();
    delete e;
  }
  return 0;
}

}  // namespace

int main(int argc, char** argv) {
  if (argc < 2) {
    std::fprintf(stderr,
                 "usage: %s <info|single|mem|pool|batch> ...\n"
                 "  info   <model.rknn>\n"
                 "  single --model M [--core auto|0|1|2|7|all] [--runs 100] [--warmup 10] [--post none|seg|depth|both] [--src-w 1536 --src-h 864] [--input-file raw.rgb] [--json out]\n"
                 "  mem    --seg-model S --depth-model D [--seg-ctx 2] [--depth-ctx 2] [--seg-cores 0,1] [--depth-cores 2,0] [--dup 1] [--json out]\n"
                 "  pool   --seg-model S --depth-model D [--seg-ctx 2] [--depth-ctx 2] [--seg-cores 7,7] [--depth-cores 7,7] [--fps 10] [--seconds 10] [--window 4] [--dup 1] [--pin-a55] [--post none|seg|depth|both] [--seg-input-file raw.rgb] [--depth-input-file raw.rgb] [--src-w 1536 --src-h 864] [--depth-post-w 0 --depth-post-h 0] [--monitor-hz 1] [--json out]\n"
                 "  batch  --model M --batch 1|2|3 [--cores auto,auto,auto] [--seconds 5] [--input-file raw.rgb] [--json out]\n",
                 argv[0]);
    return 2;
  }
  std::string mode = argv[1];
  if (mode == "info") return mode_info(argc, argv);
  if (mode == "single") return mode_single(argc, argv);
  if (mode == "mem") return mode_mem(argc, argv);
  if (mode == "pool") return mode_pool(argc, argv);
  if (mode == "batch") return mode_batch(argc, argv);
  std::fprintf(stderr, "unknown mode: %s\n", mode.c_str());
  return 2;
}
