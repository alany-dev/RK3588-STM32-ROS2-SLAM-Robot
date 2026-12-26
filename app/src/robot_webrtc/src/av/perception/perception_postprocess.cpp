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
#include "robot_webrtc/av/perception/perception_postprocess.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>

#include "robot_webrtc/av/perception/perception_compensation.hpp"

namespace robot_webrtc::av
{
namespace
{
inline bool mask_at(const GridDetection & det, int x, int y)
{
  const int mx = x - det.mask_x0;
  const int my = y - det.mask_y0;
  if (mx < 0 || my < 0 || mx >= det.mask_w || my >= det.mask_h) {
    return false;
  }
  return det.mask[static_cast<size_t>(my) * det.mask_w + mx] != 0;
}

double median_of(std::vector<double> & values)
{
  if (values.empty()) {
    return 0.0;
  }
  const size_t n = values.size();
  const size_t mid = n / 2;
  std::nth_element(values.begin(), values.begin() + mid, values.end());
  const double hi = values[mid];
  if (n % 2 == 1) {
    return hi;
  }
  const double lo = *std::max_element(values.begin(), values.begin() + mid);
  return 0.5 * (lo + hi);
}

bool contact_point(
  const PlaneEstimate & plane, double u, double v, const PerceptionIntrinsics & K,
  double & gx, double & gz)
{
  const double rx = (u - K.cx) / K.fx;
  const double ry = (v - K.cy) / K.fy;
  const double den = plane.n[0] * rx + plane.n[1] * ry + plane.n[2];
  if (den >= -1e-6) {
    return false;
  }
  const double t = -plane.d0 / den;
  gx = t * rx;
  gz = t;
  return true;
}
}  // namespace

double r_class_for(int cls, bool hybrid)
{
  const bool car = cls == 2 || cls == 5 || cls == 7;
  if (!car) {
    return 0.0;
  }
  return hybrid ? 1.25 : 0.5;
}

const char * surface_method_name(int method)
{
  switch (method) {
    case 2: return "hybrid_contact";
    case 1: return "mask_depth";
    default: return "none";
  }
}

bool is_dynamic_class(int cls)
{
  return cls == 0 || cls == 1 || cls == 2 || cls == 3 || cls == 5 || cls == 7;
}

const char * class_name(int cls)
{
  switch (cls) {
    case 0: return "person";
    case 1: return "bicycle";
    case 2: return "car";
    case 3: return "motorcycle";
    case 5: return "bus";
    case 7: return "truck";
    default: return "unknown";
  }
}

int class_vmax_mps(int cls)
{
  switch (cls) {
    case 0: return 3;
    case 1: return 7;
    case 2: return 20;
    case 3: return 15;
    case 5: return 15;
    case 7: return 15;
    default: return 5;
  }
}

int class_amax_mps2(int cls)
{
  switch (cls) {
    case 0: return 2;
    case 1: return 3;
    case 2: return 5;
    case 3: return 5;
    case 5: return 4;
    case 7: return 4;
    default: return 3;
  }
}

void build_dilated_union_mask(
  const std::vector<GridDetection> & detections, int width, int height,
  std::vector<uint8_t> & out)
{
  const size_t n = static_cast<size_t>(width) * height;
  out.assign(n, 0);
  if (width <= 0 || height <= 0) {
    return;
  }
  std::vector<uint8_t> raw(n, 0);
  for (const GridDetection & det : detections) {
    if (det.mask.empty() || det.mask_w <= 0 || det.mask_h <= 0) {
      continue;
    }
    for (int y = 0; y < det.mask_h; ++y) {
      const int gy = det.mask_y0 + y;
      if (gy < 0 || gy >= height) {
        continue;
      }
      const uint8_t * src = &det.mask[static_cast<size_t>(y) * det.mask_w];
      uint8_t * dst = &raw[static_cast<size_t>(gy) * width];
      for (int x = 0; x < det.mask_w; ++x) {
        if (!src[x]) {
          continue;
        }
        const int gx = det.mask_x0 + x;
        if (gx >= 0 && gx < width) {
          dst[gx] = 1;
        }
      }
    }
  }
  // 3x3 dilation on the fusion grid (equivalent to 9x9 at full resolution).
  std::vector<uint8_t> tmp(n, 0);
  for (int y = 0; y < height; ++y) {
    const uint8_t * row = &raw[static_cast<size_t>(y) * width];
    uint8_t * trow = &tmp[static_cast<size_t>(y) * width];
    for (int x = 0; x < width; ++x) {
      trow[x] = static_cast<uint8_t>(
        row[x] || (x > 0 && row[x - 1]) || (x + 1 < width && row[x + 1]));
    }
  }
  for (int y = 0; y < height; ++y) {
    const uint8_t * cur = &tmp[static_cast<size_t>(y) * width];
    const uint8_t * up = y > 0 ? &tmp[static_cast<size_t>(y - 1) * width] : nullptr;
    const uint8_t * dn = y + 1 < height ? &tmp[static_cast<size_t>(y + 1) * width] : nullptr;
    uint8_t * dst = &out[static_cast<size_t>(y) * width];
    for (int x = 0; x < width; ++x) {
      dst[x] = static_cast<uint8_t>(
        cur[x] || (up && up[x]) || (dn && dn[x]));
    }
  }
}

PlaneEstimate estimate_road_plane(
  const GridFrame & frame, const std::vector<uint8_t> & union_mask, Rng & rng,
  const PostprocessParams & params)
{
  PlaneEstimate pl;
  if (!frame.depth || !frame.intrinsics.valid || frame.width <= 0 || frame.height <= 0) {
    return pl;
  }
  const int W = frame.width;
  const int H = frame.height;
  const PerceptionIntrinsics & K = frame.intrinsics;
  const int row0 = static_cast<int>(K.cy) + params.horizon_offset;
  std::vector<int> ys;
  std::vector<int> xs;
  ys.reserve(256);
  xs.reserve(256);
  for (int y = std::max(0, row0); y < H; ++y) {
    const uint8_t * urow = &union_mask[static_cast<size_t>(y) * W];
    for (int x = 0; x < W; ++x) {
      if (!urow[x]) {
        ys.push_back(y);
        xs.push_back(x);
      }
    }
  }
  const int cand = static_cast<int>(ys.size());
  pl.candidates = cand;
  if (cand < params.min_candidates) {
    return pl;
  }
  std::vector<int> idx(cand);
  for (int i = 0; i < cand; ++i) {
    idx[i] = i;
  }
  const int k = std::min(params.ransac_points, cand);
  for (int i = 0; i < k; ++i) {
    const int j = i + rng.below(cand - i);
    std::swap(idx[i], idx[j]);
  }
  std::vector<double> P;
  P.reserve(3 * k);
  for (int i = 0; i < k; ++i) {
    const int p = idx[i];
    const float z = frame.depth[static_cast<size_t>(ys[p]) * W + xs[p]];
    if (!std::isfinite(z) || z <= 0.5f || z >= params.max_z) {
      continue;
    }
    P.push_back((xs[p] - K.cx) * z / K.fx);
    P.push_back((ys[p] - K.cy) * z / K.fy);
    P.push_back(z);
  }
  const int nP = static_cast<int>(P.size() / 3);
  if (nP < params.min_inlier_points) {
    return pl;
  }
  std::vector<uint8_t> best;
  int bn = 0;
  std::vector<uint8_t> inl(nP);
  for (int it = 0; it < params.ransac_iters; ++it) {
    const int i0 = rng.below(nP);
    const int i1 = rng.below(nP);
    const int i2 = rng.below(nP);
    const double * a = &P[3 * i0];
    const double * b = &P[3 * i1];
    const double * c = &P[3 * i2];
    const double ux = b[0] - a[0], uy = b[1] - a[1], uz = b[2] - a[2];
    const double vx = c[0] - a[0], vy = c[1] - a[1], vz = c[2] - a[2];
    double nx = uy * vz - uz * vy;
    double ny = uz * vx - ux * vz;
    double nz = ux * vy - uy * vx;
    const double nn = std::sqrt(nx * nx + ny * ny + nz * nz);
    if (nn < 1e-9) {
      continue;
    }
    nx /= nn;
    ny /= nn;
    nz /= nn;
    if (std::abs(ny) < params.normal_cos_min) {
      continue;
    }
    const double plane_d = nx * a[0] + ny * a[1] + nz * a[2];
    int cnt = 0;
    for (int p = 0; p < nP; ++p) {
      const double * q = &P[3 * p];
      const double dd = nx * q[0] + ny * q[1] + nz * q[2] - plane_d;
      inl[p] = (std::abs(dd) < params.ransac_tol) ? 1 : 0;
      cnt += inl[p];
    }
    if (cnt > bn) {
      bn = cnt;
      best = inl;
    }
  }
  if (best.empty() || bn < params.min_plane_inliers) {
    return pl;
  }
  double mean[3] = {0.0, 0.0, 0.0};
  int m = 0;
  for (int p = 0; p < nP; ++p) {
    if (!best[p]) {
      continue;
    }
    const double * q = &P[3 * p];
    mean[0] += q[0];
    mean[1] += q[1];
    mean[2] += q[2];
    ++m;
  }
  mean[0] /= m;
  mean[1] /= m;
  mean[2] /= m;
  double cov[3][3] = {{0.0}};
  for (int p = 0; p < nP; ++p) {
    if (!best[p]) {
      continue;
    }
    const double * q = &P[3 * p];
    const double d[3] = {q[0] - mean[0], q[1] - mean[1], q[2] - mean[2]};
    for (int r = 0; r < 3; ++r) {
      for (int c = 0; c < 3; ++c) {
        cov[r][c] += d[r] * d[c];
      }
    }
  }
  double A[3][3];
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c) {
      A[r][c] = cov[r][c];
    }
  }
  double V[3][3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
  for (int sweep = 0; sweep < 12; ++sweep) {
    for (int p = 0; p < 2; ++p) {
      for (int q = p + 1; q < 3; ++q) {
        if (std::abs(A[p][q]) < 1e-18) {
          continue;
        }
        const double theta = 0.5 * std::atan2(2.0 * A[p][q], A[q][q] - A[p][p]);
        const double c = std::cos(theta);
        const double s = std::sin(theta);
        const double App = c * c * A[p][p] - 2 * s * c * A[p][q] + s * s * A[q][q];
        const double Aqq = s * s * A[p][p] + 2 * s * c * A[p][q] + c * c * A[q][q];
        const double Apq = (c * c - s * s) * A[p][q] + s * c * (A[p][p] - A[q][q]);
        for (int r = 0; r < 3; ++r) {
          if (r == p || r == q) {
            continue;
          }
          const double arp = A[r][p];
          const double arq = A[r][q];
          A[r][p] = A[p][r] = c * arp - s * arq;
          A[r][q] = A[q][r] = s * arp + c * arq;
        }
        A[p][p] = App;
        A[q][q] = Aqq;
        A[p][q] = A[q][p] = Apq;
        for (int r = 0; r < 3; ++r) {
          const double Vrp = c * V[r][p] - s * V[r][q];
          const double Vrq = s * V[r][p] + c * V[r][q];
          V[r][p] = Vrp;
          V[r][q] = Vrq;
        }
      }
    }
  }
  int mi = 0;
  for (int i = 1; i < 3; ++i) {
    if (A[i][i] < A[mi][mi]) {
      mi = i;
    }
  }
  double nv[3] = {V[0][mi], V[1][mi], V[2][mi]};
  const double nl = std::sqrt(nv[0] * nv[0] + nv[1] * nv[1] + nv[2] * nv[2]);
  nv[0] /= nl;
  nv[1] /= nl;
  nv[2] /= nl;
  if (nv[1] > 0) {
    nv[0] = -nv[0];
    nv[1] = -nv[1];
    nv[2] = -nv[2];
  }
  const double d0 = -(nv[0] * mean[0] + nv[1] * mean[1] + nv[2] * mean[2]);
  double res = 0.0;
  for (int p = 0; p < nP; ++p) {
    if (!best[p]) {
      continue;
    }
    const double * q = &P[3 * p];
    res += std::abs(nv[0] * q[0] + nv[1] * q[1] + nv[2] * q[2] + d0);
  }
  pl.valid = true;
  pl.n[0] = nv[0];
  pl.n[1] = nv[1];
  pl.n[2] = nv[2];
  pl.d0 = d0;
  pl.inliers = bn;
  pl.inlier_ratio = static_cast<double>(bn) / nP;
  pl.residual = res / bn;
  return pl;
}

Target3D estimate_target_3d(
  const GridFrame & frame, const GridDetection & detection,
  const PlaneEstimate & plane, const PostprocessParams & params)
{
  Target3D tg;
  tg.track_id = detection.track_id;
  tg.cls = detection.cls;
  if (!frame.depth || !frame.intrinsics.valid || frame.width <= 0 || frame.height <= 0) {
    return tg;
  }
  const int W = frame.width;
  const int H = frame.height;
  const PerceptionIntrinsics & K = frame.intrinsics;
  const double * box = detection.box_grid;
  const int bx0 = std::max(0, static_cast<int>(std::floor(box[0])));
  const int by0 = std::max(0, static_cast<int>(std::floor(box[1])));
  const int bx1 = std::min(W - 1, static_cast<int>(std::floor(box[2])));
  const int by1 = std::min(H - 1, static_cast<int>(std::floor(box[3])));
  tg.cut_bottom = box[3] >= H - 1 - params.cut_margin;
  tg.cut_left = box[0] <= params.cut_margin;
  tg.cut_right = box[2] >= W - 1 - params.cut_margin;
  tg.mask_touch = detection.cut.mask_touch;
  if (plane.valid) {
    const double u = (box[0] + box[2]) / 2.0;
    const double v = box[3];
    if (contact_point(plane, u, v, K, tg.gx, tg.gz)) {
      tg.contact_ok = true;
    }
  }
  std::vector<double> zs, xs, ys;
  for (int y = by0; y <= by1; ++y) {
    for (int x = bx0; x <= bx1; ++x) {
      if (!mask_at(detection, x, y)) {
        continue;
      }
      bool interior = true;
      for (int dy = -params.erode_radius; dy <= params.erode_radius && interior; ++dy) {
        for (int dx = -params.erode_radius; dx <= params.erode_radius; ++dx) {
          if (dx * dx + dy * dy > params.erode_radius * params.erode_radius) {
            continue;
          }
          if (!mask_at(detection, x + dx, y + dy)) {
            interior = false;
            break;
          }
        }
      }
      if (!interior) {
        continue;
      }
      const float z = frame.depth[static_cast<size_t>(y) * W + x];
      if (!std::isfinite(z) || z <= 0.0f) {
        continue;
      }
      zs.push_back(z);
      xs.push_back((x - K.cx) * z / K.fx);
      ys.push_back((y - K.cy) * z / K.fy);
    }
  }
  tg.mask_px = static_cast<int>(zs.size());
  if (tg.mask_px < 5) {
    return tg;
  }
  tg.z_e = median_of(zs);
  tg.x_e = median_of(xs);
  tg.y_e = median_of(ys);
  const bool use_contact = plane.valid && tg.contact_ok && !tg.cut_bottom &&
    tg.gz <= params.hy_max &&
    std::abs(tg.gz / tg.z_e - 1.0) <= params.hy_dis;
  const double sx = use_contact ? tg.gx : tg.x_e;
  const double sz = use_contact ? tg.gz : tg.z_e;
  const double dist = std::sqrt(sx * sx + sz * sz);
  if (dist <= 0.0) {
    return tg;
  }
  const float r = static_cast<float>(r_class_for(detection.cls, use_contact));
  const double cx_ = sx + r * sx / dist;
  const double cz_ = sz + r * sz / dist;
  tg.valid = true;
  tg.method = use_contact ? 2 : 1;
  tg.r_used = r;
  tg.pos_camera = Vec3d{cx_, tg.y_e, cz_};
  tg.pos_map = rigid_transform_point(frame.map_from_camera, tg.pos_camera);
  return tg;
}

SpeedEst estimate_theil_sen_speed(
  const std::vector<TrackSample> & history, double now_s, int track_id,
  const PostprocessParams & params)
{
  SpeedEst se;
  se.track_id = track_id;
  std::vector<TrackSample> window;
  for (const TrackSample & s : history) {
    if (s.t > now_s - params.speed_window_s && s.t <= now_s + 1e-9) {
      window.push_back(s);
    }
  }
  se.samples = static_cast<int>(window.size());
  if (static_cast<int>(window.size()) < params.speed_min_samples) {
    return se;
  }
  const double coverage =
    (window.back().t - window.front().t) / params.speed_window_s;
  double max_gap = 0.0;
  for (size_t i = 1; i < window.size(); ++i) {
    max_gap = std::max(max_gap, window[i].t - window[i - 1].t);
  }
  se.coverage = coverage;
  se.max_gap_s = max_gap;
  if (coverage < params.speed_min_coverage || max_gap > params.speed_max_gap_s) {
    return se;
  }
  const int axis_a = params.horizontal_axis_a;
  const int axis_b = params.horizontal_axis_b;
  auto axis_value = [](const TrackSample & s, int axis) {
      switch (axis) {
        case 0: return s.x;
        case 1: return s.y;
        default: return s.z;
      }
    };
  std::vector<double> sa, sb;
  for (size_t i = 0; i < window.size(); ++i) {
    for (size_t j = i + 1; j < window.size(); ++j) {
      const double dt = window[j].t - window[i].t;
      if (dt <= 1e-9) {
        continue;
      }
      sa.push_back((axis_value(window[j], axis_a) - axis_value(window[i], axis_a)) / dt);
      sb.push_back((axis_value(window[j], axis_b) - axis_value(window[i], axis_b)) / dt);
    }
  }
  if (sa.empty()) {
    return se;
  }
  const double va = median_of(sa);
  const double vb = median_of(sb);
  // Robust slope uncertainty from the median absolute deviation of pairwise
  // slopes (per horizontal axis).
  auto slope_sigma = [](const std::vector<double> & slopes, double median) {
      std::vector<double> dev;
      dev.reserve(slopes.size());
      for (double s : slopes) {
        dev.push_back(std::abs(s - median));
      }
      return 1.4826 * median_of(dev);
    };
  const double sigma_a = slope_sigma(sa, va);
  const double sigma_b = slope_sigma(sb, vb);
  se.v = Vec3d{};
  if (axis_a == 0) {
    se.v.x = va;
  } else if (axis_a == 1) {
    se.v.y = va;
  } else {
    se.v.z = va;
  }
  if (axis_b == 0) {
    se.v.x = vb;
  } else if (axis_b == 1) {
    se.v.y = vb;
  } else {
    se.v.z = vb;
  }
  se.speed_mps = std::sqrt(va * va + vb * vb);
  se.speed_kmh = se.speed_mps * 3.6;
  se.sigma_mps = std::sqrt(sigma_a * sigma_a + sigma_b * sigma_b);
  se.valid = true;
  return se;
}
}  // namespace robot_webrtc::av
