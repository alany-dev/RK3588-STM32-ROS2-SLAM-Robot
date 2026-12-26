// Standalone test / fixture runner for seg_decode (YOLO26n-seg one2many reference).
//
// Board build (with RKNN runtime, model run + native output dump):
//   g++ -O3 -std=c++17 -pthread -DSEG_DECODE_TEST_WITH_RKNN seg_decode_test.cpp seg_decode.cpp \
//       -I. -I/home/cat/.local/include -L/home/cat/.local/lib -Wl,-rpath,/home/cat/.local/lib \
//       -lrknnrt -o seg_decode_test
// Host/x86 fixture-only build (no RKNN):
//   g++ -O3 -std=c++17 seg_decode_test.cpp seg_decode.cpp -I. -o seg_decode_test
//
// Modes:
//   run    --model M --input-list LIST --out-dir DIR [--dump-dir DIR] [--limit N] [--core auto|7|...]
//          LIST lines: raw_rgb_path image_id width height (raw RGB is model-input size NHWC)
//   decode --det-file D --proto-file P --out JSON ... (fixture only)
//   bench  --det-file D --proto-file P --iters N ... (pure decode timing)
//
// JSON detections: boxes in original image coords (x1,y1,x2,y2 double), cls 0..nc-1,
// score float, mask_rect [x0,y0,w,h], mask_b64 bit-packed row-major (LSB first).

#include "seg_decode.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <map>
#include <string>
#include <vector>

#if defined(__linux__)
#include <sched.h>
#endif

#ifdef SEG_DECODE_TEST_WITH_RKNN
#include <rknn_api.h>
#endif

namespace {

double now_ms() {
  return std::chrono::duration<double, std::milli>(
             std::chrono::steady_clock::now().time_since_epoch())
      .count();
}

const char* mask_space_name(yolo26::MaskSpace s) {
  switch (s) {
    case yolo26::MaskSpace::Model:
      return "model";
    case yolo26::MaskSpace::Proto:
      return "proto";
    default:
      return "image";
  }
}

yolo26::MaskMode parse_mask_mode(const std::string& s) {
  if (s == "model") return yolo26::MaskMode::Model;
  if (s == "proto") return yolo26::MaskMode::Proto;
  return yolo26::MaskMode::Image;
}

const char* mask_mode_name(yolo26::MaskMode m) {
  switch (m) {
    case yolo26::MaskMode::Model:
      return "model";
    case yolo26::MaskMode::Proto:
      return "proto";
    default:
      return "image";
  }
}

yolo26::AffinityMode parse_affinity(const std::string& s) {
  if (s == "a55") return yolo26::AffinityMode::A55;
  if (s == "a76") return yolo26::AffinityMode::A76;
  if (s == "all") return yolo26::AffinityMode::All;
  return yolo26::AffinityMode::None;
}

void pin_current_cpu(const std::string& token) {
  if (token.empty() || token == "none" || token == "auto") return;
#if defined(__linux__)
  int cpu = std::atoi(token.c_str());
  cpu_set_t set;
  CPU_ZERO(&set);
  CPU_SET(cpu, &set);
  if (sched_setaffinity(0, sizeof(set), &set) != 0) {
    std::fprintf(stderr, "sched_setaffinity(cpu=%d) failed\n", cpu);
  }
#else
  (void)token;
#endif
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

int parse_core_token(const std::string& s) {
  if (s.empty() || s == "auto") return 0;
  if (s == "all") return 0xffff;
  if (s == "0_1_2" || s == "core012" || s == "CORE_0_1_2") return 7;
  if (s.size() == 1 && s[0] >= '0' && s[0] <= '2') return 1 << (s[0] - '0');
  int mask = std::atoi(s.c_str());
  if (mask < 3 || mask > 7) {
    std::fprintf(stderr, "bad core mask: %s\n", s.c_str());
    std::exit(2);
  }
  return mask;
}

struct Percentiles {
  double mean = 0, p50 = 0, p95 = 0, p99 = 0, max = 0;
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
  double sum = 0;
  for (double x : v) sum += x;
  p.mean = sum / v.size();
  return p;
}

std::string pct_json(const Percentiles& p) {
  char buf[256];
  std::snprintf(buf, sizeof(buf),
                "{\"n\":%zu,\"mean\":%.4f,\"p50\":%.4f,\"p95\":%.4f,\"p99\":%.4f,\"max\":%.4f}",
                p.n, p.mean, p.p50, p.p95, p.p99, p.max);
  return buf;
}

std::string json_escape(const std::string& s) {
  std::string o;
  for (char c : s) {
    if (c == '"' || c == '\\') {
      o += '\\';
      o += c;
    } else if (c == '\n') {
      o += "\\n";
    } else {
      o += c;
    }
  }
  return o;
}

std::string base64(const std::vector<uint8_t>& data) {
  static const char* k = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
  std::string out;
  out.reserve(((data.size() + 2) / 3) * 4);
  size_t i = 0;
  while (i + 3 <= data.size()) {
    uint32_t v = ((uint32_t)data[i] << 16) | ((uint32_t)data[i + 1] << 8) | data[i + 2];
    out.push_back(k[(v >> 18) & 63]);
    out.push_back(k[(v >> 12) & 63]);
    out.push_back(k[(v >> 6) & 63]);
    out.push_back(k[v & 63]);
    i += 3;
  }
  if (i < data.size()) {
    uint32_t v = (uint32_t)data[i] << 16;
    if (i + 1 < data.size()) v |= (uint32_t)data[i + 1] << 8;
    out.push_back(k[(v >> 18) & 63]);
    out.push_back(k[(v >> 12) & 63]);
    out.push_back(i + 1 < data.size() ? k[(v >> 6) & 63] : '=');
    out.push_back('=');
  }
  return out;
}

std::vector<uint8_t> pack_mask(const yolo26::SegDetection& d) {
  const int stride = (d.mask_w + 7) / 8;
  std::vector<uint8_t> packed((size_t)stride * d.mask_h, 0);
  for (int y = 0; y < d.mask_h; ++y) {
    const uint8_t* row = d.mask.data() + (size_t)y * d.mask_w;
    uint8_t* dst = packed.data() + (size_t)y * stride;
    for (int x = 0; x < d.mask_w; ++x) {
      if (row[x]) dst[x >> 3] |= (uint8_t)(1u << (x & 7));
    }
  }
  return packed;
}

struct DecodeInputs {
  std::vector<uint8_t> det;
  std::vector<uint8_t> proto;
  yolo26::ScalarType det_type = yolo26::ScalarType::F16;
  yolo26::ScalarType proto_type = yolo26::ScalarType::F16;
  yolo26::ProtoLayout proto_layout = yolo26::ProtoLayout::NHWC;
  int anchors = 8400;
  int proto_h = 160;
  int proto_w = 160;
  int nc = 80;
  int n_coeff = 32;
  int input_size = 640;
  yolo26::Letterbox lb;
};

DecodeInputs make_inputs(const Args& a) {
  DecodeInputs in;
  in.det = read_file(a.get("det-file"));
  in.proto = read_file(a.get("proto-file"));
  if (a.get("det-type", "f16") == "f32") in.det_type = yolo26::ScalarType::F32;
  if (a.get("proto-type", "f16") == "f32") in.proto_type = yolo26::ScalarType::F32;
  if (a.get("proto-layout", "nhwc") == "nchw") in.proto_layout = yolo26::ProtoLayout::NCHW;
  in.anchors = a.get_int("anchors", 8400);
  in.proto_h = a.get_int("proto-h", 160);
  in.proto_w = a.get_int("proto-w", 160);
  in.nc = a.get_int("nc", 80);
  in.n_coeff = a.get_int("n-coeff", 32);
  in.input_size = a.get_int("input-size", 640);
  in.lb.img_w = a.get_int("src-w", 0);
  in.lb.img_h = a.get_int("src-h", 0);
  in.lb.input_w = in.input_size;
  in.lb.input_h = in.input_size;
  if (a.has("new-w") && a.has("new-h")) {
    in.lb.new_w = a.get_int("new-w");
    in.lb.new_h = a.get_int("new-h");
  } else {
    double scale = std::min((double)in.input_size / in.lb.img_w,
                            (double)in.input_size / in.lb.img_h);
    in.lb.new_w = (int)std::nearbyint(in.lb.img_w * scale);
    in.lb.new_h = (int)std::nearbyint(in.lb.img_h * scale);
  }
  in.lb.pad_l = a.has("pad-l") ? a.get_int("pad-l") : (in.input_size - in.lb.new_w) / 2;
  in.lb.pad_t = a.has("pad-t") ? a.get_int("pad-t") : (in.input_size - in.lb.new_h) / 2;
  return in;
}

yolo26::SegPostOptions make_opts(const Args& a, const DecodeInputs& in) {
  yolo26::SegPostOptions opt;
  opt.nc = in.nc;
  opt.n_coeff = in.n_coeff;
  if (a.has("conf")) opt.conf_thres = (float)std::atof(a.get("conf").c_str());
  if (a.has("iou")) opt.iou_thres = (float)std::atof(a.get("iou").c_str());
  if (a.has("max-det")) opt.max_det = a.get_int("max-det", 300);
  if (a.has("mask-thres")) opt.mask_thres = (float)std::atof(a.get("mask-thres").c_str());
  if (a.get("masks", "1") == "0") opt.want_masks = false;
  opt.mask_mode = parse_mask_mode(a.get("mask-mode", "image"));
  opt.threads = a.get_int("threads", 1);
  opt.simd = a.get_int("simd", 0) != 0;
  opt.fast_bilinear = a.get_int("fast-bilinear", 0) != 0;
  opt.reuse_output = a.get_int("reuse-output", 0) != 0;
  opt.profile = a.get_int("profile", 0) != 0;
  opt.worker_affinity = parse_affinity(a.get("worker-affinity", "none"));
  return opt;
}

void decode_once(const DecodeInputs& in, const yolo26::SegPostOptions& opt,
                 std::vector<yolo26::SegDetection>& dets, yolo26::SegDecodeStats* stats) {
  yolo26::SegDecoder dec(opt);
  yolo26::RawTensor dt;
  dt.data = in.det.data();
  dt.bytes = in.det.size();
  dt.type = in.det_type;
  yolo26::RawTensor pt;
  pt.data = in.proto.data();
  pt.bytes = in.proto.size();
  pt.type = in.proto_type;
  dec.decode(dt, in.anchors, pt, in.proto_h, in.proto_w, in.proto_layout, in.lb, dets, stats);
}

std::string dets_json(const DecodeInputs& in, const std::vector<yolo26::SegDetection>& dets) {
  std::string s;
  s.reserve(dets.size() * 2048);
  s += "{\"n\":" + std::to_string(dets.size()) + ",\"dets\":[";
  char buf[512];
  for (size_t i = 0; i < dets.size(); ++i) {
    if (i) s += ",";
    const auto& d = dets[i];
    std::snprintf(buf, sizeof(buf),
                  "{\"x1\":%.17g,\"y1\":%.17g,\"x2\":%.17g,\"y2\":%.17g,\"score\":%.9g,\"cls\":%d,"
                  "\"mask_space\":\"%s\",\"mask_rect\":[%d,%d,%d,%d],\"mask_b64\":\"",
                  d.x1, d.y1, d.x2, d.y2, (double)d.score, d.cls,
                  mask_space_name(d.mask_space), d.mask_x0, d.mask_y0, d.mask_w, d.mask_h);
    s += buf;
    s += base64(pack_mask(d));
    s += "\"}";
  }
  s += "]}";
  (void)in;
  return s;
}

int mode_decode(int argc, char** argv) {
  Args a = parse_args(argc, argv, 2);
  if (!a.has("det-file") || !a.has("proto-file") || !a.has("out")) {
    std::fprintf(stderr, "decode requires --det-file --proto-file --out\n");
    return 2;
  }
  DecodeInputs in = make_inputs(a);
  yolo26::SegPostOptions opt = make_opts(a, in);
  if (a.has("cpu")) pin_current_cpu(a.get("cpu"));
  std::vector<yolo26::SegDetection> dets;
  yolo26::SegDecodeStats st;
  double t0 = now_ms();
  decode_once(in, opt, dets, &st);
  double t1 = now_ms();
  std::string base = dets_json(in, dets);
  std::string out = "{\"image_id\":\"" + json_escape(a.get("image-id", "fixture")) + "\",";
  out += "\"src_w\":" + std::to_string(in.lb.img_w) + ",\"src_h\":" + std::to_string(in.lb.img_h) +
         ",\"new_w\":" + std::to_string(in.lb.new_w) + ",\"new_h\":" + std::to_string(in.lb.new_h) +
         ",\"pad_l\":" + std::to_string(in.lb.pad_l) + ",\"pad_t\":" +
         std::to_string(in.lb.pad_t) + ",\"anchors\":" + std::to_string(in.anchors) +
         ",\"proto_h\":" + std::to_string(in.proto_h) + ",\"proto_w\":" +
         std::to_string(in.proto_w) + ",\"nc\":" + std::to_string(in.nc) +
         ",\"n_coeff\":" + std::to_string(in.n_coeff) + ",\"det_type\":\"" +
         (in.det_type == yolo26::ScalarType::F16 ? "f16" : "f32") + "\",\"proto_type\":\"" +
         (in.proto_type == yolo26::ScalarType::F16 ? "f16" : "f32") +
         "\",\"proto_layout\":\"" +
         (in.proto_layout == yolo26::ProtoLayout::NHWC ? "nhwc" : "nchw") +
         "\",\"mask_mode\":\"" + mask_mode_name(opt.mask_mode) + "\",\"threads\":" +
         std::to_string(opt.threads) + ",\"simd\":" + (opt.simd ? "true" : "false") +
         ",\"fast_bilinear\":" + (opt.fast_bilinear ? "true" : "false") +
         ",\"reuse_output\":" + (opt.reuse_output ? "true" : "false") +
         ",\"conf_thres\":" + std::to_string(opt.conf_thres) +
         ",\"decode_ms\":" + std::to_string(t1 - t0) + ",\"stats\":{\"anchors\":" +
         std::to_string(st.anchors) + ",\"rows\":" + std::to_string(st.rows) +
         ",\"above_conf\":" + std::to_string(st.above_conf) +
         ",\"after_nms\":" + std::to_string(st.after_nms) +
         ",\"emitted\":" + std::to_string(st.emitted) +
         ",\"skipped_invalid_box\":" + std::to_string(st.skipped_invalid_box) +
         ",\"skipped_empty_mask\":" + std::to_string(st.skipped_empty_mask) + "},";
  out += base.substr(1);  // merge {"n":...}
  std::ofstream f(a.get("out"));
  f << out << "\n";
  std::printf("%s\n", out.c_str());
  return 0;
}

int mode_bench(int argc, char** argv) {
  Args a = parse_args(argc, argv, 2);
  if (!a.has("det-file") || !a.has("proto-file")) {
    std::fprintf(stderr, "bench requires --det-file --proto-file\n");
    return 2;
  }
  DecodeInputs in = make_inputs(a);
  int iters = a.get_int("iters", 50);
  int warmup = a.get_int("warmup", 2);
  yolo26::SegPostOptions opt = make_opts(a, in);
  if (a.has("cpu")) pin_current_cpu(a.get("cpu"));
  yolo26::SegDecoder dec(opt);
  yolo26::RawTensor dt;
  dt.data = in.det.data();
  dt.bytes = in.det.size();
  dt.type = in.det_type;
  yolo26::RawTensor pt;
  pt.data = in.proto.data();
  pt.bytes = in.proto.size();
  pt.type = in.proto_type;
  std::vector<yolo26::SegDetection> dets;
  yolo26::SegDecodeStats st;
  for (int i = 0; i < warmup; ++i) {
    dec.decode(dt, in.anchors, pt, in.proto_h, in.proto_w, in.proto_layout, in.lb, dets, &st);
  }
  std::vector<double> times;
  volatile uint64_t checksum = 0;
  for (int i = 0; i < iters; ++i) {
    double t0 = now_ms();
    dec.decode(dt, in.anchors, pt, in.proto_h, in.proto_w, in.proto_layout, in.lb, dets, &st);
    double t1 = now_ms();
    times.push_back(t1 - t0);
    uint64_t c = dets.size();
    for (const auto& d : dets) c += d.mask.size();
    checksum += c;
  }
  Percentiles p = pct(times);
  std::string out = "{\"mode\":\"bench\",\"iters\":" + std::to_string(iters) +
                    ",\"mask_mode\":\"" + mask_mode_name(opt.mask_mode) + "\",\"threads\":" +
                    std::to_string(opt.threads) + ",\"simd\":" + (opt.simd ? "true" : "false") +
                    ",\"fast_bilinear\":" + (opt.fast_bilinear ? "true" : "false") +
                    ",\"reuse_output\":" + (opt.reuse_output ? "true" : "false") +
                    ",\"conf\":" + std::to_string(opt.conf_thres) +
                    ",\"iou\":" + std::to_string(opt.iou_thres) +
                    ",\"max_det\":" + std::to_string(opt.max_det) +
                    ",\"mask_thres\":" + std::to_string(opt.mask_thres) +
                    ",\"worker_affinity\":\"" + a.get("worker-affinity", "none") +
                    "\",\"cpu\":\"" + a.get("cpu", "none") +
                    "\",\"src_w\":" + std::to_string(in.lb.img_w) +
                    ",\"src_h\":" + std::to_string(in.lb.img_h) +
                    ",\"detections\":" + std::to_string(dets.size()) +
                    ",\"stats\":{\"above_conf\":" + std::to_string(st.above_conf) +
                    ",\"after_nms\":" + std::to_string(st.after_nms) +
                    ",\"emitted\":" + std::to_string(st.emitted) +
                    ",\"skipped_invalid_box\":" + std::to_string(st.skipped_invalid_box) +
                    ",\"skipped_empty_mask\":" + std::to_string(st.skipped_empty_mask) +
                    ",\"total_ms\":" + std::to_string(st.total_ms) +
                    ",\"scan_ms\":" + std::to_string(st.scan_ms) +
                    ",\"cand_ms\":" + std::to_string(st.cand_ms) +
                    ",\"nms_ms\":" + std::to_string(st.nms_ms) +
                    ",\"transform_ms\":" + std::to_string(st.transform_ms) +
                    ",\"map_ms\":" + std::to_string(st.map_ms) +
                    ",\"dot_ms\":" + std::to_string(st.dot_ms) +
                    ",\"up1_ms\":" + std::to_string(st.up1_ms) +
                    ",\"alloc_ms\":" + std::to_string(st.alloc_ms) +
                    ",\"up2_ms\":" + std::to_string(st.up2_ms) +
                    ",\"emit_ms\":" + std::to_string(st.emit_ms) +
                    "},\"checksum\":" + std::to_string((unsigned long long)checksum) +
                    ",\"decode_ms\":" + pct_json(p) + "}";
  std::printf("%s\n", out.c_str());
  if (a.has("out")) {
    std::ofstream f(a.get("out"));
    f << out << "\n";
  }
  return 0;
}

#ifdef SEG_DECODE_TEST_WITH_RKNN
struct Engine {
  rknn_context ctx = 0;
  rknn_input_output_num io{};
  rknn_tensor_attr in_attr{};
  std::vector<rknn_tensor_attr> out_attrs;
  rknn_tensor_mem* in_mem = nullptr;
  std::vector<rknn_tensor_mem*> out_mems;
  std::string api_version, drv_version;
  int input_w = 0, input_h = 0;

  bool init(const std::vector<uint8_t>& model, int mask) {
    int ret = rknn_init(&ctx, const_cast<uint8_t*>(model.data()), model.size(), 0, nullptr);
    if (ret < 0) {
      std::fprintf(stderr, "rknn_init failed: %d\n", ret);
      return false;
    }
    rknn_sdk_version ver{};
    if (rknn_query(ctx, RKNN_QUERY_SDK_VERSION, &ver, sizeof(ver)) == 0) {
      api_version = ver.api_version;
      drv_version = ver.drv_version;
    }
    if (rknn_query(ctx, RKNN_QUERY_IN_OUT_NUM, &io, sizeof(io)) != 0) {
      std::fprintf(stderr, "query IN_OUT_NUM failed\n");
      return false;
    }
    in_attr.index = 0;
    rknn_query(ctx, RKNN_QUERY_NATIVE_INPUT_ATTR, &in_attr, sizeof(in_attr));
    out_attrs.resize(io.n_output);
    for (uint32_t i = 0; i < io.n_output; ++i) {
      out_attrs[i].index = i;
      rknn_query(ctx, RKNN_QUERY_NATIVE_NHWC_OUTPUT_ATTR, &out_attrs[i], sizeof(out_attrs[i]));
    }
    ret = rknn_set_core_mask(ctx, (rknn_core_mask)mask);
    if (ret < 0) {
      std::fprintf(stderr, "rknn_set_core_mask(%d) failed: %d\n", mask, ret);
      return false;
    }
    input_w = (int)in_attr.dims[1];
    input_h = (int)in_attr.dims[2];
    uint32_t w = in_attr.dims[1], h = in_attr.dims[2], c = in_attr.dims[3];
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
    return true;
  }

  int run() { return rknn_run(ctx, nullptr); }

  void release() {
    if (in_mem) rknn_destroy_mem(ctx, in_mem);
    for (auto* m : out_mems) {
      if (m) rknn_destroy_mem(ctx, m);
    }
    out_mems.clear();
    if (ctx) rknn_destroy(ctx);
    ctx = 0;
  }
};

int mode_run(int argc, char** argv) {
  Args a = parse_args(argc, argv, 2);
  if (!a.has("model") || !a.has("input-list") || !a.has("out-dir")) {
    std::fprintf(stderr, "run requires --model --input-list --out-dir\n");
    return 2;
  }
  std::string model_path = a.get("model");
  std::string out_dir = a.get("out-dir");
  std::string dump_dir = a.get("dump-dir");
  int limit = a.get_int("limit", 0);
  int mask = parse_core_token(a.get("core", "auto"));
  auto model = read_file(model_path);
  Engine eng;
  if (!eng.init(model, mask)) return 1;

  int det_idx = -1, proto_idx = -1;
  for (size_t i = 0; i < eng.out_attrs.size(); ++i) {
    const auto& at = eng.out_attrs[i];
    if (at.n_dims == 4 && at.dims[3] == 32) proto_idx = (int)i;
    else if (at.n_dims == 3) det_idx = (int)i;
  }
  if (det_idx < 0 || proto_idx < 0) {
    std::fprintf(stderr, "cannot identify det/proto outputs (n_output=%u)\n", eng.io.n_output);
    return 1;
  }
  const auto& det_attr = eng.out_attrs[det_idx];
  const auto& proto_attr = eng.out_attrs[proto_idx];
  const int rows = (int)det_attr.dims[1];
  const int anchors = (int)det_attr.dims[2];
  const int proto_h = (int)proto_attr.dims[1];
  const int proto_w = (int)proto_attr.dims[2];
  const int n_coeff = (int)proto_attr.dims[3];
  const int nc = rows - 4 - n_coeff;
  std::fprintf(stderr,
               "model=%s api=%s drv=%s input=%dx%d outputs: det[%d]={%d,%d} proto[%d]={%d,%d,%d} "
               "nc=%d n_coeff=%d\n",
               model_path.c_str(), eng.api_version.c_str(), eng.drv_version.c_str(), eng.input_w,
               eng.input_h, det_idx, rows, anchors, proto_idx, proto_h, proto_w, n_coeff, nc,
               n_coeff);

  std::ifstream lf(a.get("input-list"));
  if (!lf) {
    std::fprintf(stderr, "cannot open input list: %s\n", a.get("input-list").c_str());
    return 1;
  }
  struct Row {
    std::string rgb, id;
    int w = 0, h = 0;
  };
  std::vector<Row> rows_list;
  std::string line;
  while (std::getline(lf, line)) {
    if (line.empty() || line[0] == '#') continue;
    Row r;
    int w = 0, h = 0;
    char path[1024], id[256];
    if (std::sscanf(line.c_str(), "%1023s %255s %d %d", path, id, &w, &h) == 4) {
      r.rgb = path;
      r.id = id;
      r.w = w;
      r.h = h;
      rows_list.push_back(r);
    }
  }
  if (limit > 0 && (int)rows_list.size() > limit) rows_list.resize(limit);
  int done = 0;
  long long total_dets = 0;
  for (const auto& r : rows_list) {
    auto rgb = read_file(r.rgb);
    if (rgb.size() != eng.in_mem->size) {
      std::fprintf(stderr, "input size %zu != %u for %s\n", rgb.size(), eng.in_mem->size,
                   r.rgb.c_str());
      return 1;
    }
    std::memcpy(eng.in_mem->virt_addr, rgb.data(), rgb.size());
    int ret = eng.run();
    if (ret != 0) {
      std::fprintf(stderr, "rknn_run failed: %d\n", ret);
      return 1;
    }
    if (!dump_dir.empty()) {
      std::ofstream f(dump_dir + "/" + r.id + "_det.f16", std::ios::binary);
      f.write((const char*)eng.out_mems[det_idx]->virt_addr, det_attr.size);
      std::ofstream g(dump_dir + "/" + r.id + "_proto.f16", std::ios::binary);
      g.write((const char*)eng.out_mems[proto_idx]->virt_addr, proto_attr.size);
    }
    int input_size = eng.input_w;
    double scale = std::min((double)input_size / r.w, (double)input_size / r.h);
    yolo26::Letterbox lb;
    lb.img_w = r.w;
    lb.img_h = r.h;
    lb.new_w = (int)std::nearbyint(r.w * scale);
    lb.new_h = (int)std::nearbyint(r.h * scale);
    lb.pad_l = (input_size - lb.new_w) / 2;
    lb.pad_t = (input_size - lb.new_h) / 2;
    lb.input_w = input_size;
    lb.input_h = eng.input_h;
    yolo26::SegPostOptions opt;
    opt.nc = nc;
    opt.n_coeff = n_coeff;
    yolo26::SegDecoder dec(opt);
    yolo26::RawTensor dt;
    dt.data = eng.out_mems[det_idx]->virt_addr;
    dt.bytes = det_attr.size;
    dt.type = yolo26::ScalarType::F16;
    yolo26::RawTensor pt;
    pt.data = eng.out_mems[proto_idx]->virt_addr;
    pt.bytes = proto_attr.size;
    pt.type = yolo26::ScalarType::F16;
    std::vector<yolo26::SegDetection> dets;
    yolo26::SegDecodeStats st;
    dec.decode(dt, anchors, pt, proto_h, proto_w, yolo26::ProtoLayout::NHWC, lb, dets, &st);
    std::ofstream f(out_dir + "/" + r.id + ".json");
    f << "{\"image_id\":\"" << json_escape(r.id) << "\",\"src_w\":" << r.w
      << ",\"src_h\":" << r.h << ",\"new_w\":" << lb.new_w << ",\"new_h\":" << lb.new_h
      << ",\"pad_l\":" << lb.pad_l << ",\"pad_t\":" << lb.pad_t << ",\"anchors\":" << anchors
      << ",\"proto_h\":" << proto_h << ",\"proto_w\":" << proto_w << ",\"nc\":" << nc
      << ",\"n_coeff\":" << n_coeff
      << ",\"det_type\":\"f16\",\"proto_type\":\"f16\",\"proto_layout\":\"nhwc\",\"stats\":{"
      << "\"anchors\":" << st.anchors << ",\"rows\":" << st.rows
      << ",\"above_conf\":" << st.above_conf << ",\"after_nms\":" << st.after_nms
      << ",\"emitted\":" << st.emitted
      << ",\"skipped_invalid_box\":" << st.skipped_invalid_box
      << ",\"skipped_empty_mask\":" << st.skipped_empty_mask << "},";
    std::string dj = dets_json(DecodeInputs{}, dets);
    f << dj.substr(1) << "\n";
    total_dets += dets.size();
    if (!dump_dir.empty()) {
      std::ofstream m(dump_dir + "/" + r.id + ".meta.json");
      m << "{\"image_id\":\"" << json_escape(r.id) << "\",\"src_w\":" << r.w
        << ",\"src_h\":" << r.h << ",\"new_w\":" << lb.new_w << ",\"new_h\":" << lb.new_h
        << ",\"pad_l\":" << lb.pad_l << ",\"pad_t\":" << lb.pad_t << ",\"input_w\":" << input_size
        << ",\"input_h\":" << eng.input_h << ",\"anchors\":" << anchors << ",\"rows\":" << rows
        << ",\"proto_h\":" << proto_h << ",\"proto_w\":" << proto_w << ",\"nc\":" << nc
        << ",\"n_coeff\":" << n_coeff << ",\"det_file\":\"" << r.id
        << "_det.f16\",\"proto_file\":\"" << r.id << "_proto.f16\"}\n";
    }
    ++done;
    if (done % 5 == 0) std::fprintf(stderr, "  %d/%zu dets=%lld\n", done, rows_list.size(), total_dets);
  }
  std::printf("{\"mode\":\"run\",\"model\":\"%s\",\"images\":%d,\"dets\":%lld,\"out_dir\":\"%s\"}\n",
              json_escape(model_path).c_str(), done, total_dets, json_escape(out_dir).c_str());
  eng.release();
  return 0;
}
#endif

}  // namespace

int main(int argc, char** argv) {
  if (argc < 2) {
    std::fprintf(stderr,
                 "usage: %s <run|decode|bench> ...\n"
                 "  run    --model M --input-list LIST --out-dir DIR [--dump-dir DIR] [--limit N]\n"
                 "  decode --det-file D --proto-file P --out JSON --src-w W --src-h H [...]\n"
                 "  bench  --det-file D --proto-file P --iters N [--out JSON]\n",
                 argv[0]);
    return 2;
  }
  std::string mode = argv[1];
  if (mode == "decode") return mode_decode(argc, argv);
  if (mode == "bench") return mode_bench(argc, argv);
#ifdef SEG_DECODE_TEST_WITH_RKNN
  if (mode == "run") return mode_run(argc, argv);
#endif
  std::fprintf(stderr, "unknown or unsupported mode: %s\n", mode.c_str());
  return 2;
}
