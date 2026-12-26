// RGA letterbox -> RKNN input memory direct-write validation for RK3588.
// Tests NV12 (stabilized frame) -> RGB888 letterbox into rknn_tensor_mem.fd (UINT8 NHWC input),
// compares against a CPU bilinear letterbox reference and validates the RKNN output matches.
//
// Build on RK3588:
//   g++ -O2 -std=c++17 tools/npu/yolo26/rga_letterbox_test.cpp -I/usr/include/rga \
//     -I/home/cat/.local/include -L/home/cat/.local/lib -Wl,-rpath,/home/cat/.local/lib \
//     -lrknnrt -lrga -o /tmp/rga_letterbox_test
//
// Usage:
//   rga_letterbox_test --model M [--src-w 1536 --src-h 864] [--iters 100] [--json out]

#include <rknn_api.h>
#include <cstddef>
#include <rga/im2d.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <string>
#include <vector>

namespace {

double now_ms() {
  return std::chrono::duration<double, std::milli>(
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

float half_to_float(uint16_t h) {
  uint32_t sign = (uint32_t)(h & 0x8000u) << 16;
  uint32_t exp = (h >> 10) & 0x1f;
  uint32_t mant = h & 0x3ff;
  uint32_t f;
  if (exp == 0) {
    if (mant == 0) {
      f = sign;
    } else {
      exp = 127 - 15 + 1;
      while (!(mant & 0x400)) {
        mant <<= 1;
        exp--;
      }
      mant &= 0x3ff;
      f = sign | (exp << 23) | (mant << 13);
    }
  } else if (exp == 31) {
    f = sign | 0x7f800000 | (mant << 13);
  } else {
    f = sign | ((exp + 127 - 15) << 23) | (mant << 13);
  }
  float out;
  std::memcpy(&out, &f, 4);
  return out;
}

struct Args {
  std::string model;
  int src_w = 1536;
  int src_h = 864;
  int iters = 100;
  std::string json;
  bool dump = false;
  bool stretch = false;
  bool memset_sync = false;
  std::string nv12_path;
};

Args parse_args(int argc, char** argv) {
  Args a;
  for (int i = 1; i < argc; ++i) {
    std::string k = argv[i];
    if (k == "--dump") { a.dump = true; continue; }
    if (k == "--stretch") { a.stretch = true; continue; }
    if (k == "--memset-sync") { a.memset_sync = true; continue; }
    if (i + 1 >= argc) break;
    std::string v = argv[++i];
    if (k == "--model") a.model = v;
    else if (k == "--src-w") a.src_w = std::atoi(v.c_str());
    else if (k == "--src-h") a.src_h = std::atoi(v.c_str());
    else if (k == "--iters") a.iters = std::atoi(v.c_str());
    else if (k == "--json") a.json = v;
    else if (k == "--src-nv12") a.nv12_path = v;
  }
  return a;
}

void fill_nv12(std::vector<uint8_t>& nv12, int w, int h) {
  nv12.assign((size_t)w * h * 3 / 2, 128);
  uint8_t* y = nv12.data();
  uint8_t* uv = nv12.data() + (size_t)w * h;
  for (int r = 0; r < h; ++r) {
    for (int c = 0; c < w; ++c) {
      // textured scene: gradient + checker + colour blocks (chroma varied too)
      int v = (r * 255) / (h - 1);
      int u = (c * 255) / (w - 1);
      int chk = ((r / 32 + c / 32) & 1) ? 40 : 0;
      y[r * w + c] = (uint8_t)std::min(255, std::max(16, (v + chk) % 236 + 16));
      (void)u;
    }
  }
  for (int r = 0; r < h / 2; ++r) {
    for (int c = 0; c < w / 2; ++c) {
      int bx = (c * 4) / (w / 2);  // 4 chroma blocks
      uint8_t uu = 128, vv = 128;
      if (bx == 0) { uu = 90; vv = 200; }
      else if (bx == 1) { uu = 200; vv = 90; }
      else if (bx == 2) { uu = 80; vv = 80; }
      uv[(r * (w / 2) + c) * 2 + 0] = uu;
      uv[(r * (w / 2) + c) * 2 + 1] = vv;
    }
  }
}

inline void yuv_to_rgb(int Y, int U, int V, uint8_t* rgb) {
  // BT.601 limited range (RGA default for NV12 -> RGB888)
  int c = Y - 16, d = U - 128, e = V - 128;
  int r = (298 * c + 409 * e + 128) >> 8;
  int g = (298 * c - 100 * d - 208 * e + 128) >> 8;
  int b = (298 * c + 516 * d + 128) >> 8;
  rgb[0] = (uint8_t)std::min(255, std::max(0, r));
  rgb[1] = (uint8_t)std::min(255, std::max(0, g));
  rgb[2] = (uint8_t)std::min(255, std::max(0, b));
}

void cpu_letterbox(const std::vector<uint8_t>& nv12, int src_w, int src_h, int dst_w, int dst_h,
                   int new_w, int new_h, int pad_l, int pad_t, std::vector<uint8_t>& rgb) {
  rgb.assign((size_t)dst_w * dst_h * 3, 114);
  const uint8_t* Y = nv12.data();
  const uint8_t* UV = nv12.data() + (size_t)src_w * src_h;
  for (int dy = 0; dy < new_h; ++dy) {
    double sy = (dy + 0.5) * src_h / new_h - 0.5;
    int y0 = (int)std::floor(sy);
    double fy = sy - y0;
    int y1 = std::min(std::max(y0 + 1, 0), src_h - 1);
    y0 = std::min(std::max(y0, 0), src_h - 1);
    for (int dx = 0; dx < new_w; ++dx) {
      double sx = (dx + 0.5) * src_w / new_w - 0.5;
      int x0 = (int)std::floor(sx);
      double fx = sx - x0;
      int x1 = std::min(std::max(x0 + 1, 0), src_w - 1);
      x0 = std::min(std::max(x0, 0), src_w - 1);
      auto bil = [&](const uint8_t* p, int stride) {
        double a = p[y0 * stride + x0] * (1 - fx) + p[y0 * stride + x1] * fx;
        double b = p[y1 * stride + x0] * (1 - fx) + p[y1 * stride + x1] * fx;
        return a * (1 - fy) + b * fy;
      };
      double yy = bil(Y, src_w);
      // chroma plane is half-resolution interleaved UV (row stride = src_w bytes)
      int cw = src_w / 2, ch = src_h / 2;
      double sxc = (dx + 0.5) * cw / new_w - 0.5;
      double syc = (dy + 0.5) * ch / new_h - 0.5;
      int cx0 = (int)std::floor(sxc), cy0 = (int)std::floor(syc);
      double fxc = sxc - cx0, fyc = syc - cy0;
      int cx1 = std::min(std::max(cx0 + 1, 0), cw - 1);
      int cy1 = std::min(std::max(cy0 + 1, 0), ch - 1);
      cx0 = std::min(std::max(cx0, 0), cw - 1);
      cy0 = std::min(std::max(cy0, 0), ch - 1);
      auto uv_at = [&](int cx, int cy, int off) {
        return (double)UV[((size_t)cy * cw + cx) * 2 + off];
      };
      double uu = (uv_at(cx0, cy0, 0) * (1 - fxc) + uv_at(cx1, cy0, 0) * fxc) * (1 - fyc) +
                  (uv_at(cx0, cy1, 0) * (1 - fxc) + uv_at(cx1, cy1, 0) * fxc) * fyc;
      double vv = (uv_at(cx0, cy0, 1) * (1 - fxc) + uv_at(cx1, cy0, 1) * fxc) * (1 - fyc) +
                  (uv_at(cx0, cy1, 1) * (1 - fxc) + uv_at(cx1, cy1, 1) * fxc) * fyc;
      uint8_t* out = &rgb[((size_t)(dy + pad_t) * dst_w + (dx + pad_l)) * 3];
      yuv_to_rgb((int)std::lround(yy), (int)std::lround(uu), (int)std::lround(vv), out);
    }
  }
}

struct RKEngine {
  rknn_context ctx = 0;
  rknn_input_output_num io{};
  rknn_tensor_attr in_attr{};
  std::vector<rknn_tensor_attr> out_attrs;
  rknn_tensor_mem* in_mem = nullptr;
  std::vector<rknn_tensor_mem*> out_mems;
  rknn_mem_size mem_size{};

  bool init(const std::vector<uint8_t>& model) {
    int ret = rknn_init(&ctx, const_cast<uint8_t*>(model.data()), model.size(), 0, nullptr);
    if (ret < 0) {
      std::fprintf(stderr, "rknn_init failed: %d\n", ret);
      return false;
    }
    rknn_query(ctx, RKNN_QUERY_IN_OUT_NUM, &io, sizeof(io));
    rknn_query(ctx, RKNN_QUERY_MEM_SIZE, &mem_size, sizeof(mem_size));
    in_attr.index = 0;
    rknn_query(ctx, RKNN_QUERY_NATIVE_INPUT_ATTR, &in_attr, sizeof(in_attr));
    out_attrs.resize(io.n_output);
    for (uint32_t i = 0; i < io.n_output; ++i) {
      out_attrs[i].index = i;
      rknn_query(ctx, RKNN_QUERY_NATIVE_NHWC_OUTPUT_ATTR, &out_attrs[i], sizeof(out_attrs[i]));
    }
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
    if (!in_mem) return false;
    if (rknn_set_io_mem(ctx, in_mem, &in_attr) < 0) return false;
    for (uint32_t i = 0; i < io.n_output; ++i) {
      rknn_tensor_mem* m = rknn_create_mem(ctx, out_attrs[i].size_with_stride);
      if (!m) return false;
      out_mems.push_back(m);
      if (rknn_set_io_mem(ctx, m, &out_attrs[i]) < 0) return false;
    }
    return true;
  }

  int run() { return rknn_run(ctx, nullptr); }

  std::vector<float> read_output_f32(size_t idx) const {
    const uint16_t* p = (const uint16_t*)out_mems[idx]->virt_addr;
    size_t n = out_mems[idx]->size / 2;
    std::vector<float> out(n);
    for (size_t i = 0; i < n; ++i) out[i] = half_to_float(p[i]);
    return out;
  }

  void release() {
    if (in_mem) rknn_destroy_mem(ctx, in_mem);
    for (auto* m : out_mems) if (m) rknn_destroy_mem(ctx, m);
    if (ctx) rknn_destroy(ctx);
  }
};

struct Stats {
  double mean = 0, p50 = 0, p95 = 0, max = 0;
};

Stats stats(std::vector<double> v) {
  Stats s;
  if (v.empty()) return s;
  std::sort(v.begin(), v.end());
  double sum = 0;
  for (double x : v) sum += x;
  s.mean = sum / v.size();
  s.p50 = v[(size_t)(v.size() * 0.50)];
  s.p95 = v[(size_t)std::min(v.size() - 1, (size_t)std::ceil(v.size() * 0.95) - 1)];
  s.max = v.back();
  return s;
}

}  // namespace

int main(int argc, char** argv) {
  Args a = parse_args(argc, argv);
  if (a.model.empty()) {
    std::fprintf(stderr, "usage: %s --model M [--src-w 1536 --src-h 864] [--iters 100] [--json out]\n",
                 argv[0]);
    return 2;
  }
  auto model = read_file(a.model);
  RKEngine eng;
  if (!eng.init(model)) return 1;
  const int dst_w = (int)eng.in_attr.dims[1];
  const int dst_h = (int)eng.in_attr.dims[2];
  const int w_stride = eng.in_attr.w_stride ? (int)eng.in_attr.w_stride : dst_w;
  int new_w, new_h, pad_l, pad_t;
  if (a.stretch) {
    // YOLO26-depth Ultralytics predictor uses scale_fill=True (stretch, no padding).
    new_w = dst_w;
    new_h = dst_h;
    pad_l = 0;
    pad_t = 0;
  } else {
    const double scale = std::min((double)dst_w / a.src_w, (double)dst_h / a.src_h);
    new_w = (int)std::lround(a.src_w * scale);
    new_h = (int)std::lround(a.src_h * scale);
    pad_l = (dst_w - new_w) / 2;
    pad_t = (dst_h - new_h) / 2;
  }

  std::vector<uint8_t> nv12;
  if (!a.nv12_path.empty()) {
    nv12 = read_file(a.nv12_path);
    size_t need = (size_t)a.src_w * a.src_h * 3 / 2;
    if (nv12.size() != need) {
      std::fprintf(stderr, "nv12 size %zu != expected %zu\n", nv12.size(), need);
      return 2;
    }
  } else {
    fill_nv12(nv12, a.src_w, a.src_h);
  }
  std::vector<uint8_t> cpu_rgb;
  cpu_letterbox(nv12, a.src_w, a.src_h, dst_w, dst_h, new_w, new_h, pad_l, pad_t, cpu_rgb);

  // Source as a dma-buf fd as well (EIS stabilized frame lease uses dma-heap/dma-buf fd).
  rknn_tensor_mem* src_mem = rknn_create_mem(eng.ctx, nv12.size());
  if (!src_mem) {
    std::fprintf(stderr, "rknn_create_mem(src nv12) failed\n");
    return 1;
  }
  std::memcpy(src_mem->virt_addr, nv12.data(), nv12.size());
  rknn_mem_sync(eng.ctx, src_mem, RKNN_MEMORY_SYNC_TO_DEVICE);

  rga_buffer_t dst = wrapbuffer_fd_t(eng.in_mem->fd, dst_w, dst_h, w_stride, dst_h,
                                     RK_FORMAT_RGB_888);
  rga_buffer_t src_va = wrapbuffer_virtualaddr_t(nv12.data(), a.src_w, a.src_h, a.src_w, a.src_h,
                                                 RK_FORMAT_YCbCr_420_SP);
  rga_buffer_t src_fd = wrapbuffer_fd_t(src_mem->fd, a.src_w, a.src_h, a.src_w, a.src_h,
                                        RK_FORMAT_YCbCr_420_SP);
  im_rect srect{0, 0, a.src_w, a.src_h};
  im_rect drect{pad_l, pad_t, new_w, new_h};
  im_rect prect{0, 0, 0, 0};
  im_rect full{0, 0, dst_w, dst_h};
  rga_buffer_t pat{};

  // --- RGA direct path: prefill border, then improcess NV12->RGB888 into the drect of input mem.
  // RGA imfill color is a packed 0xRRGGBB value for RGB888 (114 gray = 0x727272).
  // --memset-sync replicates robot_webrtc's RknnModelExecutor border fill.
  auto fill_dst = [&]() -> IM_STATUS {
    if (a.memset_sync) {
      std::memset(eng.in_mem->virt_addr, 114, eng.in_mem->size);
      rknn_mem_sync(eng.ctx, eng.in_mem, RKNN_MEMORY_SYNC_TO_DEVICE);
      return IM_STATUS_SUCCESS;
    }
    return imfill(dst, full, 0x727272, 1);
  };
  IM_STATUS st = fill_dst();
  IM_STATUS st2 = improcess(src_va, dst, pat, srect, drect, prect, -1, nullptr, nullptr, 0);
  int ret = eng.run();
  std::printf("rga: imfill=%d improcess=%d (%s) rknn_run=%d\n", (int)st, (int)st2,
              imStrError_t(st2), ret);
  // copy RGA-written input mem back and compare with CPU letterbox
  rknn_mem_sync(eng.ctx, eng.in_mem, RKNN_MEMORY_SYNC_FROM_DEVICE);
  std::vector<uint8_t> rga_rgb(eng.in_mem->size);
  std::memcpy(rga_rgb.data(), eng.in_mem->virt_addr, eng.in_mem->size);
  double sum_abs = 0, max_abs = 0, sum_ref = 0, sum_rga = 0, sum_ref2 = 0, sum_rga2 = 0,
         sum_prod = 0;
  size_t inner_n = (size_t)new_w * new_h * 3;
  size_t border_bad = 0;
  for (int y = 0; y < dst_h; ++y) {
    for (int x = 0; x < dst_w; ++x) {
      const uint8_t* c = &cpu_rgb[((size_t)y * dst_w + x) * 3];
      const uint8_t* r = &rga_rgb[((size_t)y * dst_w + x) * 3];
      bool inside = (x >= pad_l && x < pad_l + new_w && y >= pad_t && y < pad_t + new_h);
      if (!inside) {
        if (r[0] != 114 || r[1] != 114 || r[2] != 114) border_bad++;
      }
      for (int k = 0; k < 3; ++k) {
        double d = std::fabs((double)r[k] - (double)c[k]);
        if (inside) {
          sum_abs += d;
          if (d > max_abs) max_abs = d;
          sum_ref += c[k];
          sum_rga += r[k];
          sum_ref2 += (double)c[k] * c[k];
          sum_rga2 += (double)r[k] * r[k];
          sum_prod += (double)c[k] * r[k];
        }
      }
    }
  }
  double n = (double)inner_n;
  double cov = sum_prod / n - (sum_ref / n) * (sum_rga / n);
  double vr = sum_ref2 / n - (sum_ref / n) * (sum_ref / n);
  double vg = sum_rga2 / n - (sum_rga / n) * (sum_rga / n);
  double ncc = (vr > 0 && vg > 0) ? cov / std::sqrt(vr * vg) : 1.0;
  std::printf(
      "pixel: inner_mad=%.4f inner_max=%.1f ncc=%.6f border_bad=%zu border_total=%zu\n",
      sum_abs / inner_n, max_abs, ncc, border_bad,
      (size_t)(dst_w * dst_h - new_w * new_h));
  std::printf("sample border rga=(%u,%u,%u) cpu=(%u,%u,%u) inner rga=(%u,%u,%u) cpu=(%u,%u,%u)\n",
              rga_rgb[0], rga_rgb[1], rga_rgb[2], cpu_rgb[0], cpu_rgb[1], cpu_rgb[2],
              rga_rgb[((size_t)pad_t * dst_w + pad_l) * 3], rga_rgb[((size_t)pad_t * dst_w + pad_l) * 3 + 1], rga_rgb[((size_t)pad_t * dst_w + pad_l) * 3 + 2],
              cpu_rgb[((size_t)pad_t * dst_w + pad_l) * 3], cpu_rgb[((size_t)pad_t * dst_w + pad_l) * 3 + 1], cpu_rgb[((size_t)pad_t * dst_w + pad_l) * 3 + 2]);
  // Model output equivalence: CPU letterbox input vs RGA letterbox input.
  std::memcpy(eng.in_mem->virt_addr, cpu_rgb.data(), eng.in_mem->size);
  ret = eng.run();
  if (ret != 0) {
    std::fprintf(stderr, "rknn_run(cpu input) failed: %d\n", ret);
    return 1;
  }
  std::vector<float> out_cpu = eng.read_output_f32(0);
  // re-run RGA path to read its output
  fill_dst();
  improcess(src_va, dst, pat, srect, drect, prect, -1, nullptr, nullptr, 0);
  ret = eng.run();
  std::vector<float> out_rga = eng.read_output_f32(0);
  double out_mad = 0, out_max = 0;
  size_t nonfinite_cpu = 0, nonfinite_rga = 0, big_cpu = 0;
  float mn_cpu = 1e30f, mx_cpu = -1e30f;
  for (size_t i = 0; i < out_cpu.size(); ++i) {
    if (!std::isfinite(out_cpu[i])) nonfinite_cpu++;
    if (!std::isfinite(out_rga[i])) nonfinite_rga++;
    if (std::isfinite(out_cpu[i])) { mn_cpu = std::min(mn_cpu, out_cpu[i]); mx_cpu = std::max(mx_cpu, out_cpu[i]); if (std::fabs(out_cpu[i]) > 1000) big_cpu++; }
    double d = std::fabs((double)out_rga[i] - (double)out_cpu[i]);
    if (std::isfinite(d)) { out_mad += d; if (d > out_max) out_max = d; }
  }
  out_mad /= (double)out_cpu.size();
  std::printf("model_out: n=%zu mad=%.6g max=%.6g nonfinite_cpu=%zu nonfinite_rga=%zu big=%zu min=%.4g max=%.4g\n", out_cpu.size(), out_mad, out_max, nonfinite_cpu, nonfinite_rga, big_cpu, mn_cpu, mx_cpu);
  if (a.dump) {
    std::ofstream("/tmp/src_nv12.bin", std::ios::binary).write((const char*)nv12.data(), nv12.size());
    std::ofstream("/tmp/cpu_rgb.bin", std::ios::binary).write((const char*)cpu_rgb.data(), cpu_rgb.size());
    std::ofstream("/tmp/rga_rgb.bin", std::ios::binary).write((const char*)rga_rgb.data(), rga_rgb.size());
    std::ofstream("/tmp/out_cpu.bin", std::ios::binary).write((const char*)out_cpu.data(), out_cpu.size() * 4);
    std::ofstream("/tmp/out_rga.bin", std::ios::binary).write((const char*)out_rga.data(), out_rga.size() * 4);
  }
  float mn_rga = 1e30f, mx_rga = -1e30f; double mean_cpu = 0, mean_rga = 0;
  for (size_t i = 0; i < out_cpu.size(); ++i) {
    if (std::isfinite(out_rga[i])) { mn_rga = std::min(mn_rga, out_rga[i]); mx_rga = std::max(mx_rga, out_rga[i]); }
    if (std::isfinite(out_cpu[i])) mean_cpu += out_cpu[i];
    if (std::isfinite(out_rga[i])) mean_rga += out_rga[i];
  }
  mean_cpu /= (double)out_cpu.size(); mean_rga /= (double)out_rga.size();
  std::printf("out_stats: cpu_mean=%.5g rga_mean=%.5g rga_min=%.5g rga_max=%.5g\n", mean_cpu, mean_rga, mn_rga, mx_rga);

  // dma-buf source fd variant (should produce identical pixels to the virtualaddr path)
  std::vector<uint8_t> rga_va_rgb = rga_rgb;
  fill_dst();
  IM_STATUS st_fd = improcess(src_fd, dst, pat, srect, drect, prect, -1, nullptr, nullptr, 0);
  rknn_mem_sync(eng.ctx, eng.in_mem, RKNN_MEMORY_SYNC_FROM_DEVICE);
  std::memcpy(rga_rgb.data(), eng.in_mem->virt_addr, eng.in_mem->size);
  size_t fd_bad = 0;
  for (size_t i = 0; i < rga_rgb.size(); ++i) {
    if (rga_rgb[i] != rga_va_rgb[i]) fd_bad++;
  }
  std::printf("rga_src_fd: improcess=%d (%s) diff_bytes=%zu\n", (int)st_fd, imStrError_t(st_fd),
              fd_bad);

  // --- timing loop
  std::vector<double> fill_ms, rga_ms, run_ms;
  for (int i = 0; i < a.iters; ++i) {
    double t0 = now_ms();
    imfill(dst, full, 0x727272, 1);
    double t1 = now_ms();
    improcess(src_va, dst, pat, srect, drect, prect, -1, nullptr, nullptr, 0);
    double t2 = now_ms();
    ret = eng.run();
    double t3 = now_ms();
    if (ret != 0) {
      std::fprintf(stderr, "run failed: %d\n", ret);
      return 1;
    }
    fill_ms.push_back(t1 - t0);
    rga_ms.push_back(t2 - t1);
    run_ms.push_back(t3 - t2);
  }
  Stats sf = stats(fill_ms), sr = stats(rga_ms), sn = stats(run_ms);
  std::string json = "{";
  json += a.stretch ? "\"mode\":\"rga_stretch\"," : "\"mode\":\"rga_letterbox\",";
  json += "\"model\":\"" + a.model + "\",";
  json += "\"src\":[" + std::to_string(a.src_w) + "," + std::to_string(a.src_h) + "],";
  json += "\"dst\":[" + std::to_string(dst_w) + "," + std::to_string(dst_h) + "],";
  json += "\"inner\":[" + std::to_string(new_w) + "," + std::to_string(new_h) + "],";
  json += "\"pad\":[" + std::to_string(pad_l) + "," + std::to_string(pad_t) + "],";
  json += "\"w_stride\":" + std::to_string(w_stride) + ",";
  json += "\"imfill_status\":" + std::to_string((int)st) + ",";
  json += "\"improcess_status\":" + std::to_string((int)st2) + ",";
  json += "\"improcess_fd_status\":" + std::to_string((int)st_fd) + ",";
  json += "\"fd_diff_bytes\":" + std::to_string(fd_bad) + ",";
  json += "\"inner_mad\":" + std::to_string(sum_abs / inner_n) + ",";
  json += "\"inner_max\":" + std::to_string(max_abs) + ",";
  json += "\"ncc\":" + std::to_string(ncc) + ",";
  json += "\"border_bad\":" + std::to_string(border_bad) + ",";
  json += "\"model_out_mad\":" + std::to_string(out_mad) + ",";
  json += "\"model_out_max\":" + std::to_string(out_max) + ",";
  char buf[512];
  std::snprintf(buf, sizeof(buf),
                "\"imfill_ms\":{\"mean\":%.3f,\"p50\":%.3f,\"p95\":%.3f,\"max\":%.3f},"
                "\"improcess_ms\":{\"mean\":%.3f,\"p50\":%.3f,\"p95\":%.3f,\"max\":%.3f},"
                "\"rknn_run_ms\":{\"mean\":%.3f,\"p50\":%.3f,\"p95\":%.3f,\"max\":%.3f}",
                sf.mean, sf.p50, sf.p95, sf.max, sr.mean, sr.p50, sr.p95, sr.max, sn.mean, sn.p50,
                sn.p95, sn.max);
  json += buf;
  json += "}";
  std::printf("%s\n", json.c_str());
  if (!a.json.empty()) {
    std::ofstream f(a.json);
    f << json << "\n";
  }
  rknn_destroy_mem(eng.ctx, src_mem);
  eng.release();
  return 0;
}
