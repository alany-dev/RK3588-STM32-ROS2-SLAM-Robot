#include "seg_decode.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <utility>

namespace yolo26 {
namespace {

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

template <typename T>
inline float load_as_float(T v);
template <>
inline float load_as_float<float>(float v) {
  return v;
}
template <>
inline float load_as_float<uint16_t>(uint16_t v) {
  return half_to_float(v);
}

struct Candidate {
  int anchor = 0;
  int cls = 0;
  float score = 0.0f;
  float x1 = 0.0f, y1 = 0.0f, x2 = 0.0f, y2 = 0.0f;
};

// OpenCV INTER_LINEAR coordinate mapping (half-pixel centers) for one axis.
// Mirrors resize.cpp: fx = (float)((d + 0.5) * (src_n / dst_n) - 0.5), with
// edge clamping. float32 weights match cv2's float path.
inline void map_coord(int d, int src_n, int dst_n, double scale, int* s0, int* s1, float* a) {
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

inline bool iou_above(const Candidate& a, const Candidate& b, float thres) {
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

}  // namespace

struct SegDecoder::Impl {
  explicit Impl(const SegPostOptions& o) : opt(o) {}

  SegPostOptions opt;
  std::vector<float> box;         // 4 * anchors
  std::vector<float> best_score;  // anchors
  std::vector<int> best_cls;      // anchors
  std::vector<uint8_t> finite;    // anchors
  std::vector<Candidate> cands;
  std::vector<uint8_t> suppressed;
  std::vector<int> keep;
  std::vector<std::vector<int>> by_cls;
  std::vector<float> coeff;
  std::vector<float> logits;
  std::vector<float> patch;
  std::vector<int> x_s0, x_s1, y_s0, y_s1;      // stage 2 (content -> image)
  std::vector<float> x_a, y_a;
  std::vector<int> s1_x_s0, s1_x_s1, s1_y_s0, s1_y_s1;  // stage 1 (proto -> canvas)
  std::vector<float> s1_x_a, s1_y_a;
};

namespace {

template <typename PT>
bool compute_mask(SegDecoder::Impl& S, const PT* proto, int proto_h, int proto_w,
                  ProtoLayout layout, const Letterbox& lb, int x0, int y0, int x1, int y1,
                  SegDetection& det) {
  const int n_coeff = S.opt.n_coeff;
  const int bw = x1 - x0;
  const int bh = y1 - y0;
  if (bw <= 0 || bh <= 0) return false;

  const double scale2_x = (double)lb.new_w / (double)lb.img_w;
  const double scale2_y = (double)lb.new_h / (double)lb.img_h;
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
  const double scale1_x = (double)proto_w / (double)lb.input_w;
  const double scale1_y = (double)proto_h / (double)lb.input_h;
  S.s1_x_s0.resize(pw_patch);
  S.s1_x_s1.resize(pw_patch);
  S.s1_x_a.resize(pw_patch);
  S.s1_y_s0.resize(ph_patch);
  S.s1_y_s1.resize(ph_patch);
  S.s1_y_a.resize(ph_patch);
  for (int i = 0; i < pw_patch; ++i) {
    map_coord(lb.pad_l + ix_min + i, proto_w, lb.input_w, scale1_x, &S.s1_x_s0[i],
              &S.s1_x_s1[i], &S.s1_x_a[i]);
  }
  for (int j = 0; j < ph_patch; ++j) {
    map_coord(lb.pad_t + iy_min + j, proto_h, lb.input_h, scale1_y, &S.s1_y_s0[j],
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
  S.logits.resize((size_t)lw * lh);
  if (layout == ProtoLayout::NHWC) {
    for (int q = q0; q <= q1; ++q) {
      for (int p = p0; p <= p1; ++p) {
        const PT* base = proto + ((size_t)q * proto_w + p) * n_coeff;
        float s = 0.0f;
        for (int c = 0; c < n_coeff; ++c) s += S.coeff[c] * load_as_float(base[c]);
        S.logits[(q - q0) * lw + (p - p0)] = s;
      }
    }
  } else {
    std::fill(S.logits.begin(), S.logits.end(), 0.0f);
    for (int c = 0; c < n_coeff; ++c) {
      const PT* plane = proto + (size_t)c * proto_h * proto_w;
      const float cc = S.coeff[c];
      for (int q = q0; q <= q1; ++q) {
        const PT* row = plane + (size_t)q * proto_w;
        for (int p = p0; p <= p1; ++p) {
          S.logits[(q - q0) * lw + (p - p0)] += cc * load_as_float(row[p]);
        }
      }
    }
  }

  S.patch.resize((size_t)pw_patch * ph_patch);
  for (int j = 0; j < ph_patch; ++j) {
    const int q0r = S.s1_y_s0[j] - q0;
    const int q1r = S.s1_y_s1[j] - q0;
    const float ay = S.s1_y_a[j];
    const float* L0 = &S.logits[(size_t)q0r * lw];
    const float* L1 = &S.logits[(size_t)q1r * lw];
    float* dst = &S.patch[(size_t)j * pw_patch];
    for (int i = 0; i < pw_patch; ++i) {
      const int x0r = S.s1_x_s0[i] - p0;
      const int x1r = S.s1_x_s1[i] - p0;
      const float ax = S.s1_x_a[i];
      const float top = ax * L0[x1r] + (1.0f - ax) * L0[x0r];
      const float bot = ax * L1[x1r] + (1.0f - ax) * L1[x0r];
      dst[i] = ay * bot + (1.0f - ay) * top;
    }
  }

  det.mask_x0 = x0;
  det.mask_y0 = y0;
  det.mask_w = bw;
  det.mask_h = bh;
  det.mask.assign((size_t)bw * bh, 0);
  bool any = false;
  for (int j = 0; j < bh; ++j) {
    const int sy0r = S.y_s0[j] - iy_min;
    const int sy1r = S.y_s1[j] - iy_min;
    const float ay = S.y_a[j];
    const float* P0 = &S.patch[(size_t)sy0r * pw_patch];
    const float* P1 = &S.patch[(size_t)sy1r * pw_patch];
    uint8_t* mrow = &det.mask[(size_t)j * bw];
    for (int i = 0; i < bw; ++i) {
      const int sx0r = S.x_s0[i] - ix_min;
      const int sx1r = S.x_s1[i] - ix_min;
      const float ax = S.x_a[i];
      const float top = ax * P0[sx1r] + (1.0f - ax) * P0[sx0r];
      const float bot = ax * P1[sx1r] + (1.0f - ax) * P1[sx0r];
      const float v = ay * bot + (1.0f - ay) * top;
      const uint8_t on = (v > S.opt.mask_thres) ? 1u : 0u;
      mrow[i] = on;
      any = any || (on != 0);
    }
  }
  return any;
}

template <typename DT, typename PT>
bool decode_impl(SegDecoder::Impl& S, const DT* det, int anchors, const PT* proto, int proto_h,
                 int proto_w, ProtoLayout layout, const Letterbox& lb,
                 std::vector<SegDetection>& out, SegDecodeStats* stats) {
  const SegPostOptions& opt = S.opt;
  const int nc = opt.nc;
  const int n_coeff = opt.n_coeff;
  const int rows = 4 + nc + n_coeff;

  const float ninf = -std::numeric_limits<float>::infinity();
  S.best_score.assign(anchors, ninf);
  S.best_cls.assign(anchors, 0);
  S.finite.assign(anchors, 1);
  S.box.resize((size_t)4 * anchors);

  // Class score max + argmax (NumPy max propagates NaN).
  for (int k = 0; k < nc; ++k) {
    const DT* row = det + (size_t)(4 + k) * anchors;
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
    const float cx = load_as_float(det[0 * (size_t)anchors + a]);
    const float cy = load_as_float(det[1 * (size_t)anchors + a]);
    const float w = load_as_float(det[2 * (size_t)anchors + a]);
    const float h = load_as_float(det[3 * (size_t)anchors + a]);
    S.box[4 * (size_t)a + 0] = cx;
    S.box[4 * (size_t)a + 1] = cy;
    S.box[4 * (size_t)a + 2] = w;
    S.box[4 * (size_t)a + 3] = h;
    if (!std::isfinite(cx) || !std::isfinite(cy) || !std::isfinite(w) || !std::isfinite(h)) {
      S.finite[a] = 0;
    }
  }
  for (int k = 0; k < n_coeff; ++k) {
    const DT* row = det + (size_t)(4 + nc + k) * anchors;
    for (int a = 0; a < anchors; ++a) {
      if (S.finite[a] && !std::isfinite(load_as_float(row[a]))) S.finite[a] = 0;
    }
  }
  S.cands.clear();
  for (int a = 0; a < anchors; ++a) {
    if (!(S.best_score[a] > opt.conf_thres) || !S.finite[a]) continue;
    const float cx = S.box[4 * (size_t)a + 0];
    const float cy = S.box[4 * (size_t)a + 1];
    const float w = S.box[4 * (size_t)a + 2];
    const float h = S.box[4 * (size_t)a + 3];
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
  const int above_conf = (int)S.cands.size();
  if ((int)S.cands.size() > 30000) {
    std::stable_sort(S.cands.begin(), S.cands.end(), [](const Candidate& a, const Candidate& b) {
      if (a.score != b.score) return a.score > b.score;
      return a.anchor < b.anchor;
    });
    S.cands.resize(30000);
  }

  S.keep.clear();
  S.suppressed.assign(S.cands.size(), 0);
  if ((int)S.by_cls.size() < nc) S.by_cls.resize(nc);
  for (int c = 0; c < nc; ++c) S.by_cls[c].clear();
  for (int i = 0; i < (int)S.cands.size(); ++i) S.by_cls[S.cands[i].cls].push_back(i);
  for (int c = 0; c < nc; ++c) {
    auto& idx = S.by_cls[c];
    if (idx.empty()) continue;
    std::stable_sort(idx.begin(), idx.end(), [&](int i, int j) {
      const float si = S.cands[i].score;
      const float sj = S.cands[j].score;
      if (si != sj) return si > sj;
      return S.cands[i].anchor < S.cands[j].anchor;
    });
    for (size_t ii = 0; ii < idx.size(); ++ii) {
      const int i = idx[ii];
      if (S.suppressed[i]) continue;
      S.keep.push_back(i);
      for (size_t jj = ii + 1; jj < idx.size(); ++jj) {
        const int j = idx[jj];
        if (S.suppressed[j]) continue;
        if (iou_above(S.cands[i], S.cands[j], opt.iou_thres)) S.suppressed[j] = 1;
      }
    }
  }
  // Python returns sorted(keep): candidate index = anchor order before max_det.
  std::sort(S.keep.begin(), S.keep.end());
  const int after_nms = (int)S.keep.size();
  if ((int)S.keep.size() > opt.max_det) {
    std::stable_sort(S.keep.begin(), S.keep.end(), [&](int i, int j) {
      const float si = S.cands[i].score;
      const float sj = S.cands[j].score;
      if (si != sj) return si > sj;
      return i < j;
    });
    S.keep.resize((size_t)opt.max_det);
  }

  out.clear();
  S.coeff.resize(n_coeff);
  int emitted = 0;
  int skipped_box = 0;
  int skipped_empty = 0;
  for (int ki : S.keep) {
    const Candidate& c = S.cands[ki];
    const double pad_l = (double)lb.pad_l;
    const double pad_t = (double)lb.pad_t;
    double ox1 = ((double)c.x1 - pad_l) * (double)lb.img_w / (double)lb.new_w;
    double oy1 = ((double)c.y1 - pad_t) * (double)lb.img_h / (double)lb.new_h;
    double ox2 = ((double)c.x2 - pad_l) * (double)lb.img_w / (double)lb.new_w;
    double oy2 = ((double)c.y2 - pad_t) * (double)lb.img_h / (double)lb.new_h;
    if (ox2 <= 0.0 || oy2 <= 0.0 || ox1 >= (double)lb.img_w || oy1 >= (double)lb.img_h) {
      ++skipped_box;
      continue;
    }
    ox1 = std::max(0.0, ox1);
    oy1 = std::max(0.0, oy1);
    ox2 = std::min((double)lb.img_w, ox2);
    oy2 = std::min((double)lb.img_h, oy2);
    if (ox2 - ox1 < 1.0 || oy2 - oy1 < 1.0) {
      ++skipped_box;
      continue;
    }
    const int x0 = std::max(0, (int)std::ceil(ox1));
    const int x1i = std::min(lb.img_w, (int)std::ceil(ox2));
    const int y0 = std::max(0, (int)std::ceil(oy1));
    const int y1i = std::min(lb.img_h, (int)std::ceil(oy2));
    if (x1i <= x0 || y1i <= y0) {
      ++skipped_empty;
      continue;
    }
    SegDetection d;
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
      out.push_back(std::move(d));
      ++emitted;
      continue;
    }
    for (int k = 0; k < n_coeff; ++k) {
      S.coeff[k] = load_as_float(det[(size_t)(4 + nc + k) * anchors + c.anchor]);
    }
    if (!compute_mask<PT>(S, proto, proto_h, proto_w, layout, lb, x0, y0, x1i, y1i, d)) {
      ++skipped_empty;
      continue;
    }
    out.push_back(std::move(d));
    ++emitted;
  }

  if (stats) {
    stats->anchors = anchors;
    stats->rows = rows;
    stats->above_conf = above_conf;
    stats->after_nms = after_nms;
    stats->emitted = emitted;
    stats->skipped_invalid_box = skipped_box;
    stats->skipped_empty_mask = skipped_empty;
  }
  return true;
}

}  // namespace

SegDecoder::SegDecoder(const SegPostOptions& options) : impl_(new Impl(options)) {}
SegDecoder::~SegDecoder() { delete impl_; }

bool SegDecoder::decode(const RawTensor& det, int anchors, const RawTensor& proto, int proto_h,
                        int proto_w, ProtoLayout proto_layout, const Letterbox& lb,
                        std::vector<SegDetection>& out, SegDecodeStats* stats) {
  const SegPostOptions& opt = impl_->opt;
  const size_t rows = (size_t)4 + (size_t)opt.nc + (size_t)opt.n_coeff;
  if (anchors <= 0 || proto_h <= 0 || proto_w <= 0) {
    throw std::invalid_argument("seg_decode: invalid tensor dimensions");
  }
  if (lb.img_w <= 0 || lb.img_h <= 0 || lb.new_w <= 0 || lb.new_h <= 0 ||
      lb.input_w <= 0 || lb.input_h <= 0) {
    throw std::invalid_argument("seg_decode: invalid letterbox");
  }
  const size_t elem_det = det.type == ScalarType::F16 ? 2u : 4u;
  const size_t elem_proto = proto.type == ScalarType::F16 ? 2u : 4u;
  const size_t det_need = rows * (size_t)anchors * elem_det;
  const size_t proto_need = (size_t)proto_h * (size_t)proto_w * (size_t)opt.n_coeff * elem_proto;
  if (det.bytes && det.bytes < det_need) {
    throw std::invalid_argument("seg_decode: detections buffer too small");
  }
  if (proto.bytes && proto.bytes < proto_need) {
    throw std::invalid_argument("seg_decode: prototypes buffer too small");
  }
  if (!det.data || !proto.data) return false;
  const bool df16 = det.type == ScalarType::F16;
  const bool pf16 = proto.type == ScalarType::F16;
  if (df16 && pf16) {
    return decode_impl<uint16_t, uint16_t>(*impl_, (const uint16_t*)det.data, anchors,
                                           (const uint16_t*)proto.data, proto_h, proto_w,
                                           proto_layout, lb, out, stats);
  }
  if (df16 && !pf16) {
    return decode_impl<uint16_t, float>(*impl_, (const uint16_t*)det.data, anchors,
                                        (const float*)proto.data, proto_h, proto_w,
                                        proto_layout, lb, out, stats);
  }
  if (!df16 && pf16) {
    return decode_impl<float, uint16_t>(*impl_, (const float*)det.data, anchors,
                                        (const uint16_t*)proto.data, proto_h, proto_w,
                                        proto_layout, lb, out, stats);
  }
  return decode_impl<float, float>(*impl_, (const float*)det.data, anchors,
                                   (const float*)proto.data, proto_h, proto_w, proto_layout, lb,
                                   out, stats);
}

const char* postprocess_name() { return "yolo26-seg-one2many-ref"; }

}  // namespace yolo26
