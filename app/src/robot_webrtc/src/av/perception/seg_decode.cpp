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
#include "robot_webrtc/av/perception/seg_decode.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstring>
#include <functional>
#include <limits>
#include <mutex>
#include <stdexcept>
#include <thread>
#include <type_traits>
#include <utility>

#if defined(__linux__)
#include <sched.h>
#endif
#if defined(__ARM_NEON)
#include <arm_neon.h>
#endif

namespace robot_webrtc::av
{
namespace
{

double now_ms()
{
  return std::chrono::duration<double, std::milli>(
    std::chrono::steady_clock::now().time_since_epoch())
         .count();
}

inline float half_to_float(uint16_t h)
{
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

template<typename T>
inline float load_as_float(T v);
template<>
inline float load_as_float<float>(float v)
{
  return v;
}
template<>
inline float load_as_float<uint16_t>(uint16_t v)
{
  return half_to_float(v);
}

// Exact f16 -> f32 conversion (NEON vector path when built with +fp16).
inline void convert_f16_to_f32(const uint16_t * src, float * dst, size_t n)
{
#if defined(__ARM_NEON) && defined(__ARM_FEATURE_FP16_VECTOR_ARITHMETIC)
  size_t i = 0;
  for (; i + 8 <= n; i += 8) {
    const float16x8_t h = vld1q_f16(reinterpret_cast<const __fp16 *>(src + i));
    vst1q_f32(dst + i, vcvt_f32_f16(vget_low_f16(h)));
    vst1q_f32(dst + i + 4, vcvt_high_f32_f16(h));
  }
  for (; i < n; ++i) {
    dst[i] = half_to_float(src[i]);
  }
#else
  for (size_t i = 0; i < n; ++i) {
    dst[i] = half_to_float(src[i]);
  }
#endif
}

// One NHWC proto pixel dotted with the 32 coefficients. The vector path changes
// only the float summation order (4-lane groups); masks are verified vs scalar.
template<typename PT>
inline float dot_row_simd(const float * coeff, const PT * base, int n_coeff)
{
#if defined(__ARM_NEON) && defined(__ARM_FEATURE_FP16_VECTOR_ARITHMETIC)
  if constexpr (std::is_same<PT, uint16_t>::value) {
    float32x4_t acc = vdupq_n_f32(0.0f);
    int c = 0;
    for (; c + 8 <= n_coeff; c += 8) {
      const float16x8_t h = vld1q_f16(reinterpret_cast<const __fp16 *>(base + c));
      const float32x4_t f0 = vcvt_f32_f16(vget_low_f16(h));
      const float32x4_t f1 = vcvt_high_f32_f16(h);
      acc = vaddq_f32(acc, vmulq_f32(vld1q_f32(coeff + c), f0));
      acc = vaddq_f32(acc, vmulq_f32(vld1q_f32(coeff + c + 4), f1));
    }
    float s = vaddvq_f32(acc);
    for (; c < n_coeff; ++c) {
      s += coeff[c] * load_as_float(base[c]);
    }
    return s;
  } else {
    float32x4_t acc = vdupq_n_f32(0.0f);
    int c = 0;
    for (; c + 4 <= n_coeff; c += 4) {
      acc = vaddq_f32(acc, vmulq_f32(vld1q_f32(coeff + c), vld1q_f32(base + c)));
    }
    float s = vaddvq_f32(acc);
    for (; c < n_coeff; ++c) {
      s += coeff[c] * base[c];
    }
    return s;
  }
#else
  float s = 0.0f;
  for (int c = 0; c < n_coeff; ++c) {
    s += coeff[c] * load_as_float(base[c]);
  }
  return s;
#endif
}

struct Candidate
{
  int anchor = 0;
  int cls = 0;
  float score = 0.0f;
  float x1 = 0.0f, y1 = 0.0f, x2 = 0.0f, y2 = 0.0f;
};

// OpenCV INTER_LINEAR coordinate mapping (half-pixel centers) for one axis.
// Mirrors resize.cpp: fx = (float)((d + 0.5) * (src_n / dst_n) - 0.5), with
// edge clamping. float32 weights match cv2 float path.
inline void map_coord(int d, int src_n, int dst_n, double scale, int * s0, int * s1, float * a)
{
  (void)dst_n;
  const float fx = static_cast<float>((static_cast<double>(d) + 0.5) * scale - 0.5);
  int s = static_cast<int>(std::floor(fx));
  float aa = fx - static_cast<float>(s);
  if (s < 0) {
    s = 0;
    aa = 0.0f;
  }
  if (s >= src_n - 1) {
    s = src_n - 1;
    aa = 0.0f;
  }
  *s0 = s;
  *s1 = std::min(s + 1, src_n - 1);
  *a = aa;
}

inline bool iou_above(const Candidate & a, const Candidate & b, float thres)
{
  const float xx1 = std::max(a.x1, b.x1);
  const float yy1 = std::max(a.y1, b.y1);
  const float xx2 = std::min(a.x2, b.x2);
  const float yy2 = std::min(a.y2, b.y2);
  const float inter = std::max(0.0f, xx2 - xx1) * std::max(0.0f, yy2 - yy1);
  const float ai = std::max(0.0f, (a.x2 - a.x1) * (a.y2 - a.y1));
  const float ar = std::max(0.0f, (b.x2 - b.x1) * (b.y2 - b.y1));
  const float iou = inter / (ai + ar - inter + 1e-9f);
  return iou > thres;  // Python keeps iou <= thres
}

// Reusable per-thread scratch (all vectors keep capacity across frames).
struct Scratch
{
  std::vector<float> coeff;
  std::vector<float> logits;
  std::vector<float> patch;
  std::vector<float> tmp;
  std::vector<int> x_s0, x_s1, y_s0, y_s1;
  std::vector<float> x_a, y_a;
  std::vector<int> s1_x_s0, s1_x_s1, s1_y_s0, s1_y_s1;
  std::vector<float> s1_x_a, s1_y_a;
};

struct Prof
{
  double map_ms = 0.0;
  double dot_ms = 0.0;
  double up1_ms = 0.0;
  double alloc_ms = 0.0;
  double up2_ms = 0.0;
};

inline void pin_thread(AffinityMode mode, int idx, int total)
{
  (void)total;
#if defined(__linux__)
  if (mode == AffinityMode::None) {return;}
  cpu_set_t set;
  CPU_ZERO(&set);
  if (mode == AffinityMode::A55) {
    CPU_SET(idx % 4, &set);
  } else if (mode == AffinityMode::A76) {
    CPU_SET(4 + (idx % 4), &set);
  } else {
    static const int order[8] = {4, 5, 6, 7, 0, 1, 2, 3};
    CPU_SET(order[idx % 8], &set);
  }
  sched_setaffinity(0, sizeof(set), &set);
#else
  (void)idx;
#endif
}

// Persistent worker pool: threads are created on the first parallel decode (warmup)
// and reused across frames, avoiding per-frame thread create/join overhead.
struct WorkerPool
{
  int nthreads = 0;
  std::vector<std::thread> threads;
  std::mutex mu;
  std::condition_variable cv_start;
  std::condition_variable cv_done;
  int epoch = 0;
  int done = 0;
  int active = 0;
  bool stop = false;
  std::function<void(int)> * fn = nullptr;

  void ensure(int n, AffinityMode am)
  {
    if (nthreads >= n) {return;}
    const int old = nthreads;
    nthreads = n;
    threads.reserve((size_t)n);  // NOLINT(readability/casting)
    for (int i = old; i < n; ++i) {
      threads.emplace_back(
        [this, i, am]() {
          if (am != AffinityMode::None) {pin_thread(am, i, nthreads);}
          std::unique_lock<std::mutex> lk(mu);
          int my_epoch = 0;
          for (;; ) {
            cv_start.wait(lk, [&]() {return stop || epoch != my_epoch;});
            if (stop) {return;}
            my_epoch = epoch;
            std::function<void(int)> * f = fn;
            lk.unlock();
            (*f)(i);
            lk.lock();
            if (++done >= active) {cv_done.notify_one();}
          }
        });
    }
  }
  void run(int n, std::function<void(int)> & f)
  {
    {
      std::lock_guard<std::mutex> g(mu);
      active = n;
      done = 0;
      fn = &f;
      ++epoch;
    }
    cv_start.notify_all();
    std::unique_lock<std::mutex> lk(mu);
    cv_done.wait(lk, [&]() {return done >= active;});
    fn = nullptr;
  }
  void shutdown()
  {
    {
      std::lock_guard<std::mutex> g(mu);
      stop = true;
    }
    cv_start.notify_all();
    for (auto & t : threads) {
      if (t.joinable()) {t.join();}
    }
    threads.clear();
    nthreads = 0;
  }
};

}  // namespace

struct SegDecoder::Impl
{
  explicit Impl(const SegPostOptions & o)
  : opt(o) {}
  ~Impl() {pool.shutdown();}

  SegPostOptions opt;
  std::vector<float> box;         // 4 * anchors
  std::vector<float> best_score;  // anchors
  std::vector<int> best_cls;      // anchors
  std::vector<uint8_t> finite;    // anchors
  std::vector<Candidate> cands;
  std::vector<uint8_t> suppressed;
  std::vector<int> keep;
  std::vector<std::vector<int>> by_cls;
  std::vector<Scratch> scratches;
  WorkerPool pool;
  std::vector<float> det_conv;
  double conv_ms_pending = 0.0;
  std::vector<std::vector<uint8_t>> mask_pool;
  std::mutex pool_mu;

  void ensure_scratches(int n)
  {
    if ((int)scratches.size() < n) {scratches.resize(n);}  // NOLINT(readability/casting)
  }
  // Recycle masks from the caller output vector into the pool (reuse_output).
  void recycle_output_masks(std::vector<SegDetection> & out)
  {
    if (!opt.reuse_output) {return;}
    for (auto & d : out) {
      if (!d.mask.empty() || d.mask.capacity() > 0) {mask_pool.push_back(std::move(d.mask));}
    }
  }
  void take_mask(std::vector<uint8_t> & buf)
  {
    std::lock_guard<std::mutex> g(pool_mu);
    if (!mask_pool.empty()) {
      buf = std::move(mask_pool.back());
      mask_pool.pop_back();
    } else {
      buf.clear();
    }
  }
  void give_mask(std::vector<uint8_t> && buf)
  {
    if (buf.capacity() == 0) {return;}
    if (mask_pool.size() >= 1024) {return;}
    std::lock_guard<std::mutex> g(pool_mu);
    mask_pool.push_back(std::move(buf));
  }
};

namespace
{

template<typename PT>
inline void dot_proto_into(
  Scratch & S, const PT * proto, int proto_h, int proto_w,
  ProtoLayout layout, int p0, int p1, int q0, int q1, int n_coeff,
  bool simd)
{
  const int lw = p1 - p0 + 1;
  if (layout == ProtoLayout::NHWC) {
    for (int q = q0; q <= q1; ++q) {
      for (int p = p0; p <= p1; ++p) {
        const PT * base = proto + (static_cast<size_t>(q) * proto_w + p) * n_coeff;
        float s;
        if (simd) {
          s = dot_row_simd<PT>(S.coeff.data(), base, n_coeff);
        } else {
          s = 0.0f;
          for (int c = 0; c < n_coeff; ++c) {
            s += S.coeff[c] * load_as_float(base[c]);
          }
        }
        S.logits[(size_t)(q - q0) * lw + (p - p0)] = s;  // NOLINT(readability/casting)
      }
    }
  } else {
    std::fill(S.logits.begin(), S.logits.end(), 0.0f);
    for (int c = 0; c < n_coeff; ++c) {
      const PT * plane = proto + (size_t)c * proto_h * proto_w;  // NOLINT(readability/casting)
      const float cc = S.coeff[c];
      for (int q = q0; q <= q1; ++q) {
        const PT * row = plane + (size_t)q * proto_w;  // NOLINT(readability/casting)
        for (int p = p0; p <= p1; ++p) {
          S.logits[static_cast<size_t>(q - q0) * lw + (p - p0)] +=
            cc * load_as_float(row[p]);
        }
      }
    }
  }
}

inline void prepare_mask(
  SegDetection & det, size_t need, std::vector<uint8_t> * recycle,
  Prof * P)
{
  if (!P) {
    if (recycle) {
      det.mask = std::move(*recycle);
      det.mask.resize(need);
    } else {
      det.mask.assign(need, 0);
    }
    return;
  }
  const double t0 = now_ms();
  if (recycle) {
    det.mask = std::move(*recycle);
    det.mask.resize(need);
  } else {
    det.mask.assign(need, 0);
  }
  P->alloc_ms += now_ms() - t0;
}

template<typename PT>
bool compute_mask(
  Scratch & S, const SegPostOptions & opt, const PT * proto, int proto_h,
  int proto_w, ProtoLayout layout, const SegLetterbox & lb, int x0, int y0,
  int x1, int y1, SegDetection & det, std::vector<uint8_t> * recycle, Prof * P)
{
  const int n_coeff = opt.n_coeff;
  const int bw = x1 - x0;
  const int bh = y1 - y0;
  if (bw <= 0 || bh <= 0) {return false;}

  const double scale2_x = (double)lb.new_w / (double)lb.img_w;  // NOLINT(readability/casting)
  const double scale2_y = (double)lb.new_h / (double)lb.img_h;  // NOLINT(readability/casting)
  const double scale1_x = (double)proto_w / (double)lb.input_w;  // NOLINT(readability/casting)
  const double scale1_y = (double)proto_h / (double)lb.input_h;  // NOLINT(readability/casting)

  double t0 = P ? now_ms() : 0.0;
  if (opt.mask_mode == MaskMode::Proto) {
    // Direct proto-grid mask: exact bilinear support in proto coords, threshold at proto.
    int s0 = 0, s1 = 0;
    float a = 0.0f;
    map_coord(x0, lb.new_w, lb.img_w, scale2_x, &s0, &s1, &a);
    const int ix_min = s0;
    map_coord(x1 - 1, lb.new_w, lb.img_w, scale2_x, &s0, &s1, &a);
    const int ix_max = s1;
    map_coord(y0, lb.new_h, lb.img_h, scale2_y, &s0, &s1, &a);
    const int iy_min = s0;
    map_coord(y1 - 1, lb.new_h, lb.img_h, scale2_y, &s0, &s1, &a);
    const int iy_max = s1;
    int px0 = 0, px1 = 0;
    map_coord(lb.pad_l + ix_min, proto_w, lb.input_w, scale1_x, &px0, &px1, &a);
    int p0 = px0;
    map_coord(lb.pad_l + ix_max, proto_w, lb.input_w, scale1_x, &px0, &px1, &a);
    int p1 = px1;
    map_coord(lb.pad_t + iy_min, proto_h, lb.input_h, scale1_y, &px0, &px1, &a);
    int q0 = px0;
    map_coord(lb.pad_t + iy_max, proto_h, lb.input_h, scale1_y, &px0, &px1, &a);
    int q1 = px1;
    p0 = std::max(0, std::min(p0, proto_w - 1));
    p1 = std::max(0, std::min(p1, proto_w - 1));
    q0 = std::max(0, std::min(q0, proto_h - 1));
    q1 = std::max(0, std::min(q1, proto_h - 1));
    const int lw = p1 - p0 + 1;
    const int lh = q1 - q0 + 1;
    if (lw <= 0 || lh <= 0) {return false;}
    if (P) {P->map_ms += now_ms() - t0; t0 = now_ms();}
    S.logits.resize((size_t)lw * lh);  // NOLINT(readability/casting)
    dot_proto_into<PT>(S, proto, proto_h, proto_w, layout, p0, p1, q0, q1, n_coeff, opt.simd);
    if (P) {P->dot_ms += now_ms() - t0; t0 = now_ms();}
    det.mask_space = MaskSpace::Proto;
    det.mask_x0 = p0;
    det.mask_y0 = q0;
    det.mask_w = lw;
    det.mask_h = lh;
    prepare_mask(det, (size_t)lw * lh, recycle, P);  // NOLINT(readability/casting)
    if (P) {t0 = now_ms();}
    const float thr = opt.mask_thres;
    bool any = false;
    for (size_t i = 0; i < (size_t)lw * lh; ++i) {  // NOLINT(readability/casting)
      const uint8_t on = (S.logits[i] > thr) ? 1u : 0u;
      det.mask[i] = on;
      any = any || (on != 0);
    }
    if (P) {P->up2_ms += now_ms() - t0;}
    return any;
  }

  // Image / Model modes share the reference image->canvas and canvas->proto mapping.
  S.x_s0.resize(bw);
  S.x_s1.resize(bw);
  S.x_a.resize(bw);
  S.y_s0.resize(bh);
  S.y_s1.resize(bh);
  S.y_a.resize(bh);
  for (int i = 0; i < bw; ++i) {
    map_coord(x0 + i, lb.new_w, lb.img_w, scale2_x, &S.x_s0[i], &S.x_s1[i], &S.x_a[i]);
  }
  for (int j = 0; j < bh; ++j) {
    map_coord(y0 + j, lb.new_h, lb.img_h, scale2_y, &S.y_s0[j], &S.y_s1[j], &S.y_a[j]);
  }
  const int ix_min = S.x_s0[0];
  const int ix_max = S.x_s1[bw - 1];
  const int iy_min = S.y_s0[0];
  const int iy_max = S.y_s1[bh - 1];
  const int pw_patch = ix_max - ix_min + 1;
  const int ph_patch = iy_max - iy_min + 1;
  S.s1_x_s0.resize(pw_patch);
  S.s1_x_s1.resize(pw_patch);
  S.s1_x_a.resize(pw_patch);
  S.s1_y_s0.resize(ph_patch);
  S.s1_y_s1.resize(ph_patch);
  S.s1_y_a.resize(ph_patch);
  for (int i = 0; i < pw_patch; ++i) {
    map_coord(
      lb.pad_l + ix_min + i, proto_w, lb.input_w, scale1_x, &S.s1_x_s0[i],
      &S.s1_x_s1[i], &S.s1_x_a[i]);
  }
  for (int j = 0; j < ph_patch; ++j) {
    map_coord(
      lb.pad_t + iy_min + j, proto_h, lb.input_h, scale1_y, &S.s1_y_s0[j],
      &S.s1_y_s1[j], &S.s1_y_a[j]);
  }
  int p0 = S.s1_x_s0[0];
  int p1 = S.s1_x_s1[0];
  for (int i = 1; i < pw_patch; ++i) {
    p0 = std::min(p0, S.s1_x_s0[i]);
    p1 = std::max(p1, S.s1_x_s1[i]);
  }
  int q0 = S.s1_y_s0[0];
  int q1 = S.s1_y_s1[0];
  for (int j = 1; j < ph_patch; ++j) {
    q0 = std::min(q0, S.s1_y_s0[j]);
    q1 = std::max(q1, S.s1_y_s1[j]);
  }
  p0 = std::max(0, std::min(p0, proto_w - 1));
  p1 = std::max(0, std::min(p1, proto_w - 1));
  q0 = std::max(0, std::min(q0, proto_h - 1));
  q1 = std::max(0, std::min(q1, proto_h - 1));
  const int lw = p1 - p0 + 1;
  const int lh = q1 - q0 + 1;
  if (P) {P->map_ms += now_ms() - t0; t0 = now_ms();}

  S.logits.resize((size_t)lw * lh);  // NOLINT(readability/casting)
  dot_proto_into<PT>(S, proto, proto_h, proto_w, layout, p0, p1, q0, q1, n_coeff, opt.simd);
  if (P) {P->dot_ms += now_ms() - t0; t0 = now_ms();}

  S.patch.resize((size_t)pw_patch * ph_patch);  // NOLINT(readability/casting)
  if (opt.fast_bilinear) {
    // Separable bilinear (bit-identical to the 2D form): horizontal to proto rows,
    // then vertical. Reuses one scratch buffer.
    const int plh = q1 - q0 + 1;
    S.tmp.resize((size_t)plh * pw_patch);  // NOLINT(readability/casting)
    for (int r = 0; r < plh; ++r) {
      const float * L = &S.logits[(size_t)r * lw];  // NOLINT(readability/casting)
      float * dst = &S.tmp[(size_t)r * pw_patch];  // NOLINT(readability/casting)
      for (int i = 0; i < pw_patch; ++i) {
        const int x0r = S.s1_x_s0[i] - p0;
        const int x1r = S.s1_x_s1[i] - p0;
        const float ax = S.s1_x_a[i];
        dst[i] = ax * L[x1r] + (1.0f - ax) * L[x0r];
      }
    }
    for (int j = 0; j < ph_patch; ++j) {
      const float ay = S.s1_y_a[j];
      const float * T0 =
        &S.tmp[static_cast<size_t>(S.s1_y_s0[j] - q0) * pw_patch];
      const float * T1 =
        &S.tmp[static_cast<size_t>(S.s1_y_s1[j] - q0) * pw_patch];
      float * dst = &S.patch[(size_t)j * pw_patch];  // NOLINT(readability/casting)
      for (int i = 0; i < pw_patch; ++i) {
        dst[i] = ay * T1[i] + (1.0f - ay) * T0[i];
      }
    }
  } else {
    for (int j = 0; j < ph_patch; ++j) {
      const int q0r = S.s1_y_s0[j] - q0;
      const int q1r = S.s1_y_s1[j] - q0;
      const float ay = S.s1_y_a[j];
      const float * L0 = &S.logits[(size_t)q0r * lw];  // NOLINT(readability/casting)
      const float * L1 = &S.logits[(size_t)q1r * lw];  // NOLINT(readability/casting)
      float * dst = &S.patch[(size_t)j * pw_patch];  // NOLINT(readability/casting)
      for (int i = 0; i < pw_patch; ++i) {
        const int x0r = S.s1_x_s0[i] - p0;
        const int x1r = S.s1_x_s1[i] - p0;
        const float ax = S.s1_x_a[i];
        const float top = ax * L0[x1r] + (1.0f - ax) * L0[x0r];
        const float bot = ax * L1[x1r] + (1.0f - ax) * L1[x0r];
        dst[i] = ay * bot + (1.0f - ay) * top;
      }
    }
  }
  if (P) {P->up1_ms += now_ms() - t0; t0 = now_ms();}

  if (opt.mask_mode == MaskMode::Model) {
    det.mask_space = MaskSpace::Model;
    det.mask_x0 = lb.pad_l + ix_min;
    det.mask_y0 = lb.pad_t + iy_min;
    det.mask_w = pw_patch;
    det.mask_h = ph_patch;
    prepare_mask(det, (size_t)pw_patch * ph_patch, recycle, P);  // NOLINT(readability/casting)
    if (P) {t0 = now_ms();}
    const float thr = opt.mask_thres;
    bool any = false;
    const size_t n = (size_t)pw_patch * ph_patch;  // NOLINT(readability/casting)
    for (size_t i = 0; i < n; ++i) {
      const uint8_t on = (S.patch[i] > thr) ? 1u : 0u;
      det.mask[i] = on;
      any = any || (on != 0);
    }
    if (P) {P->up2_ms += now_ms() - t0;}
    return any;
  }

  det.mask_space = MaskSpace::Image;
  det.mask_x0 = x0;
  det.mask_y0 = y0;
  det.mask_w = bw;
  det.mask_h = bh;
  prepare_mask(det, (size_t)bw * bh, recycle, P);  // NOLINT(readability/casting)
  if (P) {t0 = now_ms();}
  bool any = false;
  if (opt.fast_bilinear) {
    // Separable bilinear (bit-identical to the 2D form): horizontal patch rows
    // into bw-wide rows, then vertical + threshold into the mask.
    S.tmp.resize((size_t)ph_patch * bw);  // NOLINT(readability/casting)
    for (int r = 0; r < ph_patch; ++r) {
      const float * Prow = &S.patch[(size_t)r * pw_patch];  // NOLINT(readability/casting)
      float * dst = &S.tmp[(size_t)r * bw];  // NOLINT(readability/casting)
      for (int i = 0; i < bw; ++i) {
        const int sx0r = S.x_s0[i] - ix_min;
        const int sx1r = S.x_s1[i] - ix_min;
        const float ax = S.x_a[i];
        dst[i] = ax * Prow[sx1r] + (1.0f - ax) * Prow[sx0r];
      }
    }
    for (int j = 0; j < bh; ++j) {
      const float ay = S.y_a[j];
      const float * T0 = &S.tmp[(size_t)(S.y_s0[j] - iy_min) * bw];  // NOLINT(readability/casting)
      const float * T1 = &S.tmp[(size_t)(S.y_s1[j] - iy_min) * bw];  // NOLINT(readability/casting)
      uint8_t * mrow = &det.mask[(size_t)j * bw];  // NOLINT(readability/casting)
      for (int i = 0; i < bw; ++i) {
        const float v = ay * T1[i] + (1.0f - ay) * T0[i];
        const uint8_t on = (v > opt.mask_thres) ? 1u : 0u;
        mrow[i] = on;
        any = any || (on != 0);
      }
    }
  } else {
    for (int j = 0; j < bh; ++j) {
      const int sy0r = S.y_s0[j] - iy_min;
      const int sy1r = S.y_s1[j] - iy_min;
      const float ay = S.y_a[j];
      const float * P0 = &S.patch[(size_t)sy0r * pw_patch];  // NOLINT(readability/casting)
      const float * P1 = &S.patch[(size_t)sy1r * pw_patch];  // NOLINT(readability/casting)
      uint8_t * mrow = &det.mask[(size_t)j * bw];  // NOLINT(readability/casting)
      for (int i = 0; i < bw; ++i) {
        const int sx0r = S.x_s0[i] - ix_min;
        const int sx1r = S.x_s1[i] - ix_min;
        const float ax = S.x_a[i];
        const float top = ax * P0[sx1r] + (1.0f - ax) * P0[sx0r];
        const float bot = ax * P1[sx1r] + (1.0f - ax) * P1[sx0r];
        const float v = ay * bot + (1.0f - ay) * top;
        const uint8_t on = (v > opt.mask_thres) ? 1u : 0u;
        mrow[i] = on;
        any = any || (on != 0);
      }
    }
  }
  if (P) {P->up2_ms += now_ms() - t0;}
  return any;
}

struct Job
{
  int ki = 0;
  int x0 = 0, y0 = 0, x1 = 0, y1 = 0;
  SegDetection det;
  Prof prof;
  bool any = false;
};

template<typename DT, typename PT>
bool decode_impl(
  SegDecoder::Impl & S, const DT * det, int anchors, const PT * proto, int proto_h,
  int proto_w, ProtoLayout layout, const SegLetterbox & lb,
  std::vector<SegDetection> & out, SegDecodeStats * stats)
{
  const SegPostOptions & opt = S.opt;
  const int nc = opt.nc;
  const int n_coeff = opt.n_coeff;
  const int rows = 4 + nc + n_coeff;
  const double conv_ms = S.conv_ms_pending;
  S.conv_ms_pending = 0.0;
  const double t_begin = opt.profile ? now_ms() - conv_ms : 0.0;
  double t0 = t_begin;

  // Recycle previous masks (reuse_output) before clearing the output vector.
  S.recycle_output_masks(out);
  out.clear();
  S.ensure_scratches(opt.threads > 1 ? opt.threads : 1);

  const float ninf = -std::numeric_limits<float>::infinity();
  S.best_score.assign(anchors, ninf);
  S.best_cls.assign(anchors, 0);
  S.finite.assign(anchors, 1);
  S.box.resize((size_t)4 * anchors);  // NOLINT(readability/casting)

  // Class score max + argmax (NumPy max propagates NaN).
  for (int k = 0; k < nc; ++k) {
    const DT * row = det + (size_t)(4 + k) * anchors;  // NOLINT(readability/casting)
    for (int a = 0; a < anchors; ++a) {
      const float v = load_as_float(row[a]);
      if (std::isnan(v)) {
        S.best_score[a] = v;
      } else if (v > S.best_score[a]) {
        S.best_score[a] = v;
        S.best_cls[a] = k;
      }
    }
  }
  for (int a = 0; a < anchors; ++a) {
    const float cx = load_as_float(det[0 * (size_t)anchors + a]);  // NOLINT(readability/casting)
    const float cy = load_as_float(det[1 * (size_t)anchors + a]);  // NOLINT(readability/casting)
    const float w = load_as_float(det[2 * (size_t)anchors + a]);  // NOLINT(readability/casting)
    const float h = load_as_float(det[3 * (size_t)anchors + a]);  // NOLINT(readability/casting)
    S.box[4 * (size_t)a + 0] = cx;  // NOLINT(readability/casting)
    S.box[4 * (size_t)a + 1] = cy;  // NOLINT(readability/casting)
    S.box[4 * (size_t)a + 2] = w;  // NOLINT(readability/casting)
    S.box[4 * (size_t)a + 3] = h;  // NOLINT(readability/casting)
    if (!std::isfinite(cx) || !std::isfinite(cy) || !std::isfinite(w) || !std::isfinite(h)) {
      S.finite[a] = 0;
    }
  }
  for (int k = 0; k < n_coeff; ++k) {
    const DT * row = det + (size_t)(4 + nc + k) * anchors;  // NOLINT(readability/casting)
    for (int a = 0; a < anchors; ++a) {
      if (S.finite[a] && !std::isfinite(load_as_float(row[a]))) {S.finite[a] = 0;}
    }
  }
  double scan_ms = 0.0;
  if (opt.profile) {double t = now_ms(); scan_ms = t - t0; t0 = t;}

  S.cands.clear();
  for (int a = 0; a < anchors; ++a) {
    if (!(S.best_score[a] > opt.conf_thres) || !S.finite[a]) {continue;}
    const float cx = S.box[4 * (size_t)a + 0];  // NOLINT(readability/casting)
    const float cy = S.box[4 * (size_t)a + 1];  // NOLINT(readability/casting)
    const float w = S.box[4 * (size_t)a + 2];  // NOLINT(readability/casting)
    const float h = S.box[4 * (size_t)a + 3];  // NOLINT(readability/casting)
    Candidate c;
    c.anchor = a;
    c.cls = S.best_cls[a];
    c.score = S.best_score[a];
    c.x1 = cx - w * 0.5f;
    c.y1 = cy - h * 0.5f;
    c.x2 = cx + w * 0.5f;
    c.y2 = cy + h * 0.5f;
    S.cands.push_back(c);
  }
  const int above_conf = (int)S.cands.size();  // NOLINT(readability/casting)
  if ((int)S.cands.size() > 30000) {  // NOLINT(readability/casting)
    std::stable_sort(
      S.cands.begin(), S.cands.end(), [](const Candidate & a, const Candidate & b) {
        if (a.score != b.score) {return a.score > b.score;}
        return a.anchor < b.anchor;
      });
    S.cands.resize(30000);
  }
  double cand_ms = 0.0;
  if (opt.profile) {double t = now_ms(); cand_ms = t - t0; t0 = t;}

  S.keep.clear();
  S.suppressed.assign(S.cands.size(), 0);
  if ((int)S.by_cls.size() < nc) {S.by_cls.resize(nc);}  // NOLINT(readability/casting)
  for (int c = 0; c < nc; ++c) {
    S.by_cls[c].clear();
  }
  for (int i = 0; i < (int)S.cands.size(); ++i) {  // NOLINT(readability/casting)
    S.by_cls[S.cands[i].cls].push_back(i);
  }
  for (int c = 0; c < nc; ++c) {
    auto & idx = S.by_cls[c];
    if (idx.empty()) {continue;}
    std::stable_sort(
      idx.begin(), idx.end(), [&](int i, int j) {
        const float si = S.cands[i].score;
        const float sj = S.cands[j].score;
        if (si != sj) {return si > sj;}
        return S.cands[i].anchor < S.cands[j].anchor;
      });
    for (size_t ii = 0; ii < idx.size(); ++ii) {
      const int i = idx[ii];
      if (S.suppressed[i]) {continue;}
      S.keep.push_back(i);
      for (size_t jj = ii + 1; jj < idx.size(); ++jj) {
        const int j = idx[jj];
        if (S.suppressed[j]) {continue;}
        if (iou_above(S.cands[i], S.cands[j], opt.iou_thres)) {S.suppressed[j] = 1;}
      }
    }
  }
  std::sort(S.keep.begin(), S.keep.end());
  const int after_nms = (int)S.keep.size();  // NOLINT(readability/casting)
  if ((int)S.keep.size() > opt.max_det) {  // NOLINT(readability/casting)
    std::stable_sort(
      S.keep.begin(), S.keep.end(), [&](int i, int j) {
        const float si = S.cands[i].score;
        const float sj = S.cands[j].score;
        if (si != sj) {return si > sj;}
        return i < j;
      });
    S.keep.resize((size_t)opt.max_det);  // NOLINT(readability/casting)
  }
  double nms_ms = 0.0;
  if (opt.profile) {double t = now_ms(); nms_ms = t - t0; t0 = t;}

  std::vector<Job> jobs;
  jobs.reserve(S.keep.size());
  int emitted = 0;
  int skipped_box = 0;
  int skipped_empty = 0;
  for (int ki : S.keep) {
    const Candidate & c = S.cands[ki];
    const double pad_l = (double)lb.pad_l;  // NOLINT(readability/casting)
    const double pad_t = (double)lb.pad_t;  // NOLINT(readability/casting)
    const double img_w = static_cast<double>(lb.img_w);
    const double img_h = static_cast<double>(lb.img_h);
    const double new_w = static_cast<double>(lb.new_w);
    const double new_h = static_cast<double>(lb.new_h);
    double ox1 = (static_cast<double>(c.x1) - pad_l) * img_w / new_w;
    double oy1 = (static_cast<double>(c.y1) - pad_t) * img_h / new_h;
    double ox2 = (static_cast<double>(c.x2) - pad_l) * img_w / new_w;
    double oy2 = (static_cast<double>(c.y2) - pad_t) * img_h / new_h;
    if (ox2 <= 0.0 || oy2 <= 0.0 || ox1 >= img_w || oy1 >= img_h) {
      ++skipped_box;
      continue;
    }
    ox1 = std::max(0.0, ox1);
    oy1 = std::max(0.0, oy1);
    ox2 = std::min((double)lb.img_w, ox2);  // NOLINT(readability/casting)
    oy2 = std::min((double)lb.img_h, oy2);  // NOLINT(readability/casting)
    if (ox2 - ox1 < 1.0 || oy2 - oy1 < 1.0) {
      ++skipped_box;
      continue;
    }
    const int x0 = std::max(0, (int)std::ceil(ox1));  // NOLINT(readability/casting)
    const int x1i = std::min(lb.img_w, (int)std::ceil(ox2));  // NOLINT(readability/casting)
    const int y0 = std::max(0, (int)std::ceil(oy1));  // NOLINT(readability/casting)
    const int y1i = std::min(lb.img_h, (int)std::ceil(oy2));  // NOLINT(readability/casting)
    if (x1i <= x0 || y1i <= y0) {
      ++skipped_empty;
      continue;
    }
    Job j;
    j.ki = ki;
    j.x0 = x0;
    j.y0 = y0;
    j.x1 = x1i;
    j.y1 = y1i;
    SegDetection & d = j.det;
    d.x1 = ox1;
    d.y1 = oy1;
    d.x2 = ox2;
    d.y2 = oy2;
    d.score = c.score;
    d.cls = c.cls;
    if (!opt.want_masks) {
      d.mask_x0 = x0;
      d.mask_y0 = y0;
      d.mask_w = x1i - x0;
      d.mask_h = y1i - y0;
      d.mask_space = MaskSpace::Image;
      out.push_back(std::move(d));
      ++emitted;
      continue;
    }
    jobs.push_back(std::move(j));
  }
  double transform_ms = 0.0;
  if (opt.profile) {double t = now_ms(); transform_ms = t - t0; t0 = t;}

  const int nthreads = std::min(std::max(1, opt.threads), 8);
  const int njobs = (int)jobs.size();  // NOLINT(readability/casting)
  auto load_coeff = [&](Scratch & sc, const Job & j) {
      const Candidate & c = S.cands[j.ki];
      sc.coeff.resize(n_coeff);
      for (int k = 0; k < n_coeff; ++k) {
        const size_t index =
          static_cast<size_t>(4 + nc + k) * anchors + c.anchor;
        sc.coeff[k] = load_as_float(det[index]);
      }
    };
  auto run_job = [&](Scratch & sc, Job & j) {
      load_coeff(sc, j);
      std::vector<uint8_t> buf;
      std::vector<uint8_t> * recycle = nullptr;
      if (opt.reuse_output) {
        S.take_mask(buf);
        recycle = &buf;
      }
      j.any = compute_mask<PT>(
        sc, opt, proto, proto_h, proto_w, layout, lb, j.x0, j.y0, j.x1,
        j.y1, j.det, recycle, opt.profile ? &j.prof : nullptr);
      if (!j.any && opt.reuse_output) {S.give_mask(std::move(j.det.mask));}
    };

  if (nthreads <= 1 || njobs <= 1) {
    Scratch & sc = S.scratches[0];
    for (int i = 0; i < njobs; ++i) {
      run_job(sc, jobs[i]);
    }
  } else {
    S.pool.ensure(nthreads, opt.worker_affinity);
    std::atomic<int> next(0);
    std::function<void(int)> fn = [&](int t) {
        Scratch & sc = S.scratches[t];
        for (;; ) {
          const int i = next.fetch_add(1);
          if (i >= njobs) {break;}
          run_job(sc, jobs[i]);
        }
      };
    S.pool.run(nthreads, fn);
  }

  double emit_ms = 0.0;
  double te = opt.profile ? now_ms() : 0.0;
  for (int i = 0; i < njobs; ++i) {
    if (!jobs[i].any) {
      ++skipped_empty;
      continue;
    }
    out.push_back(std::move(jobs[i].det));
    ++emitted;
  }
  if (opt.profile) {emit_ms = now_ms() - te;}

  if (stats) {
    stats->anchors = anchors;
    stats->rows = rows;
    stats->above_conf = above_conf;
    stats->after_nms = after_nms;
    stats->emitted = emitted;
    stats->skipped_invalid_box = skipped_box;
    stats->skipped_empty_mask = skipped_empty;
    if (opt.profile) {
      stats->total_ms = now_ms() - t_begin;
      stats->scan_ms = scan_ms;
      stats->cand_ms = cand_ms;
      stats->nms_ms = nms_ms;
      stats->transform_ms = transform_ms;
      stats->map_ms = 0.0;
      stats->dot_ms = 0.0;
      stats->up1_ms = 0.0;
      stats->alloc_ms = 0.0;
      stats->up2_ms = 0.0;
      stats->emit_ms = emit_ms;
      for (const auto & j : jobs) {
        stats->map_ms += j.prof.map_ms;
        stats->dot_ms += j.prof.dot_ms;
        stats->up1_ms += j.prof.up1_ms;
        stats->alloc_ms += j.prof.alloc_ms;
        stats->up2_ms += j.prof.up2_ms;
      }
    }
  }
  return true;
}

}  // namespace

SegDecoder::SegDecoder(const SegPostOptions & options)
: impl_(new Impl(options)) {}
SegDecoder::~SegDecoder() {delete impl_;}

bool SegDecoder::decode(
  const SegTensor & det, int anchors, const SegTensor & proto, int proto_h,
  int proto_w, ProtoLayout proto_layout, const SegLetterbox & lb,
  std::vector<SegDetection> & out, SegDecodeStats * stats)
{
  const SegPostOptions & opt = impl_->opt;
  const size_t rows = static_cast<size_t>(4 + opt.nc + opt.n_coeff);
  if (anchors <= 0 || proto_h <= 0 || proto_w <= 0) {
    throw std::invalid_argument("seg_decode: invalid tensor dimensions");
  }
  if (lb.img_w <= 0 || lb.img_h <= 0 || lb.new_w <= 0 || lb.new_h <= 0 ||
    lb.input_w <= 0 || lb.input_h <= 0)
  {
    throw std::invalid_argument("seg_decode: invalid letterbox");
  }
  const size_t elem_det = det.type == ScalarType::F16 ? 2u : 4u;
  const size_t elem_proto = proto.type == ScalarType::F16 ? 2u : 4u;
  const size_t det_need = rows * (size_t)anchors * elem_det;  // NOLINT(readability/casting)
  const size_t proto_need = static_cast<size_t>(proto_h) *
    static_cast<size_t>(proto_w) * static_cast<size_t>(opt.n_coeff) * elem_proto;
  if (det.bytes && det.bytes < det_need) {
    throw std::invalid_argument("seg_decode: detections buffer too small");
  }
  if (proto.bytes && proto.bytes < proto_need) {
    throw std::invalid_argument("seg_decode: prototypes buffer too small");
  }
  if (!det.data || !proto.data) {return false;}
  const bool df16 = det.type == ScalarType::F16;
  const bool pf16 = proto.type == ScalarType::F16;
  if (df16 && opt.simd) {
    // Convert detections once with NEON (or scalar fallback); exact bit values.
    const double tc = opt.profile ? now_ms() : 0.0;
    impl_->det_conv.resize((size_t)rows * (size_t)anchors);  // NOLINT(readability/casting)
    convert_f16_to_f32(
      (const uint16_t *)det.data, impl_->det_conv.data(),
      (size_t)rows * (size_t)anchors);  // NOLINT(readability/casting)
    if (opt.profile) {impl_->conv_ms_pending = now_ms() - tc;}
    if (pf16) {
      return decode_impl<float, uint16_t>(
        *impl_, impl_->det_conv.data(), anchors,
        (const uint16_t *)proto.data, proto_h, proto_w,
        proto_layout, lb, out, stats);
    }
    return decode_impl<float, float>(
      *impl_, impl_->det_conv.data(), anchors,
      (const float *)proto.data, proto_h, proto_w, proto_layout,
      lb, out, stats);
  }
  if (df16 && pf16) {
    return decode_impl<uint16_t, uint16_t>(
      *impl_, (const uint16_t *)det.data, anchors,
      (const uint16_t *)proto.data, proto_h, proto_w,
      proto_layout, lb, out, stats);
  }
  if (df16 && !pf16) {
    return decode_impl<uint16_t, float>(
      *impl_, (const uint16_t *)det.data, anchors,
      (const float *)proto.data, proto_h, proto_w,
      proto_layout, lb, out, stats);
  }
  if (!df16 && pf16) {
    return decode_impl<float, uint16_t>(
      *impl_, (const float *)det.data, anchors,
      (const uint16_t *)proto.data, proto_h, proto_w,
      proto_layout, lb, out, stats);
  }
  return decode_impl<float, float>(
    *impl_, (const float *)det.data, anchors,
    (const float *)proto.data, proto_h, proto_w, proto_layout, lb,
    out, stats);
}

const char * postprocess_name() {return "yolo26-seg-one2many-ref";}

}  // namespace robot_webrtc::av
