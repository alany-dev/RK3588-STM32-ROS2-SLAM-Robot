// metric3d-style 3D postprocess (road plane RANSAC, mask depth, box-bottom
// hybrid contact, push-back r_class, Theil-Sen world speed) on a 1/4 grid.
// Ported from 参考项目/metric3d/run3d.py + score3d.py for ticket 05.
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <vector>

namespace perception {

constexpr int kHorizonOffset = 8;    // 30 px at full res * 1/4
constexpr int kRansacPoints = 600;
constexpr int kRansacIters = 80;
constexpr double kRansacTol = 0.08;
constexpr double kMaxZ = 30.0;
constexpr int kMinCandidates = 100;
constexpr int kMinInlierPoints = 100;
constexpr int kMinPlaneInliers = 50;
constexpr double kNormalCosMin = 0.9063077870366499;  // cos(25 deg)
constexpr double kHyMax = 40.0;
constexpr double kHyDis = 0.5;
constexpr int kErodeRadius = 1;
constexpr int kCutMargin = 1;
constexpr double kWinS = 3.0;
constexpr int kMinSamples = 6;
constexpr double kMinCoverage = 0.8;
constexpr double kMaxGapS = 0.7;

struct Rng {
  uint64_t state = 0x9E3779B97F4A7C15ULL;
  uint64_t next() {
    state = state * 6364136223846793005ULL + 1442695040888963407ULL;
    return state >> 33;
  }
  int below(int n) { return static_cast<int>(next() % static_cast<uint64_t>(n)); }
};

struct Det {
  int track_id = -1;
  int cls = -1;
  float conf = 0.f;
  float box[4] = {0, 0, 0, 0};
  std::vector<uint8_t> mask;  // H*W
};

struct Frame {
  int64_t t_us = 0;
  double pose[16] = {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
  std::vector<Det> dets;
  std::vector<float> depth;  // H*W
};

struct Plane {
  bool valid = false;
  double n[3] = {0, -1, 0};
  double d0 = 0.0;
  int inliers = 0;
  double inlier_ratio = 0.0;
  double residual = 0.0;
  int candidates = 0;
};

struct Target3D {
  int track_id = -1;
  int cls = -1;
  bool valid = false;
  int method = 0;  // 0 none, 1 depth, 2 hybrid_contact
  float r_used = 0.f;
  bool contact_ok = false;
  double gx = 0, gz = 0;
  double center_x = 0, center_z = 0;
  double wx = 0, wz = 0;
  bool cut_bottom = false, cut_left = false, cut_right = false, mask_touch = false;
  int mask_px = 0;
  double x_e = 0, y_e = 0, z_e = 0;
  float box[4] = {0, 0, 0, 0};
};

struct SpeedEst {
  bool valid = false;
  int track_id = -1;
  double vx = 0, vz = 0, speed_mps = 0, speed_kmh = 0;
  int samples = 0;
  double coverage = 0, max_gap_s = 0;
};

struct KIntr {
  double fx, fy, cx, cy;
};

struct TrackSample {
  double t, x, z;
};

inline float r_class_for(int cls, bool hybrid) {
  // car/truck/bus -> 1.25 (hybrid) or 0.5 (depth); person/bicycle/motorcycle -> 0
  bool car = (cls == 2 || cls == 5 || cls == 7);
  if (!car) return 0.f;
  return hybrid ? 1.25f : 0.5f;
}

inline double median_of(std::vector<double>& v) {
  if (v.empty()) return 0.0;
  const size_t n = v.size();
  const size_t mid = n / 2;
  std::nth_element(v.begin(), v.begin() + mid, v.end());
  double hi = v[mid];
  if (n % 2 == 1) return hi;
  double lo = *std::max_element(v.begin(), v.begin() + mid);
  return 0.5 * (lo + hi);
}

inline Plane road_plane(const Frame& fr, const std::vector<uint8_t>& union_mask,
                        int W, int H, const KIntr& K, Rng& rng) {
  Plane pl;
  const int row0 = static_cast<int>(K.cy) + kHorizonOffset;
  std::vector<int> ys, xs;
  for (int y = std::max(0, row0); y < H; ++y) {
    const uint8_t* urow = &union_mask[y * W];
    for (int x = 0; x < W; ++x) {
      if (!urow[x]) { ys.push_back(y); xs.push_back(x); }
    }
  }
  const int cand = static_cast<int>(ys.size());
  pl.candidates = cand;
  if (cand < kMinCandidates) return pl;
  std::vector<int> idx(cand);
  for (int i = 0; i < cand; ++i) idx[i] = i;
  const int k = std::min(kRansacPoints, cand);
  for (int i = 0; i < k; ++i) {
    int j = i + rng.below(cand - i);
    std::swap(idx[i], idx[j]);
  }
  std::vector<double> P;  // xyz triples
  P.reserve(3 * k);
  for (int i = 0; i < k; ++i) {
    const int p = idx[i];
    const float z = fr.depth[ys[p] * W + xs[p]];
    if (!std::isfinite(z) || z <= 0.5f || z >= kMaxZ) continue;
    P.push_back((xs[p] - K.cx) * z / K.fx);
    P.push_back((ys[p] - K.cy) * z / K.fy);
    P.push_back(z);
  }
  const int nP = static_cast<int>(P.size() / 3);
  if (nP < kMinInlierPoints) return pl;
  std::vector<uint8_t> best;
  int bn = 0;
  std::vector<uint8_t> inl(nP);
  for (int it = 0; it < kRansacIters; ++it) {
    const int i0 = rng.below(nP), i1 = rng.below(nP), i2 = rng.below(nP);
    const double* a = &P[3 * i0];
    const double* b = &P[3 * i1];
    const double* c = &P[3 * i2];
    double ux = b[0] - a[0], uy = b[1] - a[1], uz = b[2] - a[2];
    double vx = c[0] - a[0], vy = c[1] - a[1], vz = c[2] - a[2];
    double nx = uy * vz - uz * vy;
    double ny = uz * vx - ux * vz;
    double nz = ux * vy - uy * vx;
    double nn = std::sqrt(nx * nx + ny * ny + nz * nz);
    if (nn < 1e-9) continue;
    nx /= nn; ny /= nn; nz /= nn;
    if (std::abs(ny) < kNormalCosMin) continue;
    const double plane_d = nx * a[0] + ny * a[1] + nz * a[2];
    int cnt = 0;
    for (int p = 0; p < nP; ++p) {
      const double* q = &P[3 * p];
      const double dd = nx * q[0] + ny * q[1] + nz * q[2] - plane_d;
      inl[p] = (std::abs(dd) < kRansacTol) ? 1 : 0;
      cnt += inl[p];
    }
    if (cnt > bn) { bn = cnt; best = inl; }
  }
  if (best.empty() || bn < kMinPlaneInliers) return pl;
  // Least-squares refinement: principal axis of the inlier covariance matrix.
  double mean[3] = {0, 0, 0};
  int m = 0;
  for (int p = 0; p < nP; ++p) {
    if (!best[p]) continue;
    const double* q = &P[3 * p];
    mean[0] += q[0]; mean[1] += q[1]; mean[2] += q[2];
    ++m;
  }
  mean[0] /= m; mean[1] /= m; mean[2] /= m;
  double cov[3][3] = {{0}};
  for (int p = 0; p < nP; ++p) {
    if (!best[p]) continue;
    const double* q = &P[3 * p];
    double d[3] = {q[0] - mean[0], q[1] - mean[1], q[2] - mean[2]};
    for (int r = 0; r < 3; ++r)
      for (int c = 0; c < 3; ++c) cov[r][c] += d[r] * d[c];
  }
  // Smallest eigenvector via Jacobi rotations (3x3 symmetric).
  double A[3][3];
  for (int r = 0; r < 3; ++r) for (int c = 0; c < 3; ++c) A[r][c] = cov[r][c];
  double V[3][3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
  for (int sweep = 0; sweep < 12; ++sweep) {
    for (int p = 0; p < 2; ++p) {
      for (int q = p + 1; q < 3; ++q) {
        if (std::abs(A[p][q]) < 1e-18) continue;
        double theta = 0.5 * std::atan2(2.0 * A[p][q], A[q][q] - A[p][p]);
        double c = std::cos(theta), s = std::sin(theta);
        // A <- J^T A J, V <- V J (full symmetric Jacobi rotation)
        double App = c * c * A[p][p] - 2 * s * c * A[p][q] + s * s * A[q][q];
        double Aqq = s * s * A[p][p] + 2 * s * c * A[p][q] + c * c * A[q][q];
        double Apq = (c * c - s * s) * A[p][q] + s * c * (A[p][p] - A[q][q]);
        for (int r = 0; r < 3; ++r) {
          if (r == p || r == q) continue;
          double arp = A[r][p], arq = A[r][q];
          A[r][p] = A[p][r] = c * arp - s * arq;
          A[r][q] = A[q][r] = s * arp + c * arq;
        }
        A[p][p] = App; A[q][q] = Aqq; A[p][q] = A[q][p] = Apq;
        for (int r = 0; r < 3; ++r) {
          double Vrp = c * V[r][p] - s * V[r][q];
          double Vrq = s * V[r][p] + c * V[r][q];
          V[r][p] = Vrp; V[r][q] = Vrq;
        }
      }
    }
  }
  int mi = 0;
  for (int i = 1; i < 3; ++i) if (A[i][i] < A[mi][mi]) mi = i;
  double nv[3] = {V[0][mi], V[1][mi], V[2][mi]};
  double nl = std::sqrt(nv[0] * nv[0] + nv[1] * nv[1] + nv[2] * nv[2]);
  nv[0] /= nl; nv[1] /= nl; nv[2] /= nl;
  if (nv[1] > 0) { nv[0] = -nv[0]; nv[1] = -nv[1]; nv[2] = -nv[2]; }
  double d0 = -(nv[0] * mean[0] + nv[1] * mean[1] + nv[2] * mean[2]);
  double res = 0;
  for (int p = 0; p < nP; ++p) {
    if (!best[p]) continue;
    const double* q = &P[3 * p];
    res += std::abs(nv[0] * q[0] + nv[1] * q[1] + nv[2] * q[2] + d0);
  }
  pl.valid = true;
  pl.n[0] = nv[0]; pl.n[1] = nv[1]; pl.n[2] = nv[2];
  pl.d0 = d0;
  pl.inliers = bn;
  pl.inlier_ratio = static_cast<double>(bn) / nP;
  pl.residual = res / bn;
  return pl;
}

inline bool contact_point(const Plane& pl, double u, double v, const KIntr& K,
                          double& gx, double& gz) {
  const double rx = (u - K.cx) / K.fx;
  const double ry = (v - K.cy) / K.fy;
  const double den = pl.n[0] * rx + pl.n[1] * ry + pl.n[2];
  if (den >= -1e-6) return false;
  const double t = -pl.d0 / den;
  gx = t * rx;
  gz = t;
  return true;
}

inline Target3D target3d(const Frame& fr, const Det& det, const Plane& pl,
                         int W, int H, const KIntr& K,
                         std::vector<double>& zs, std::vector<double>& xs,
                         std::vector<double>& ys) {
  Target3D tg;
  tg.track_id = det.track_id;
  tg.cls = det.cls;
  for (int i = 0; i < 4; ++i) tg.box[i] = det.box[i];
  const int bx0 = std::max(0, static_cast<int>(std::floor(det.box[0])));
  const int by0 = std::max(0, static_cast<int>(std::floor(det.box[1])));
  const int bx1 = std::min(W - 1, static_cast<int>(std::floor(det.box[2])));
  const int by1 = std::min(H - 1, static_cast<int>(std::floor(det.box[3])));
  tg.cut_bottom = det.box[3] >= H - 1 - kCutMargin;
  tg.cut_left = det.box[0] <= kCutMargin;
  tg.cut_right = det.box[2] >= W - 1 - kCutMargin;
  if (pl.valid) {
    const double u = (det.box[0] + det.box[2]) / 2.0;
    const double v = det.box[3];
    if (contact_point(pl, u, v, K, tg.gx, tg.gz)) tg.contact_ok = true;
  }
  zs.clear(); xs.clear(); ys.clear();
  for (int y = by0; y <= by1; ++y) {
    for (int x = bx0; x <= bx1; ++x) {
      if (!det.mask[y * W + x]) continue;
      bool ok = true;
      for (int dy = -kErodeRadius; dy <= kErodeRadius && ok; ++dy) {
        for (int dx = -kErodeRadius; dx <= kErodeRadius; ++dx) {
          if (dx * dx + dy * dy > kErodeRadius * kErodeRadius) continue;
          const int nx = x + dx, ny = y + dy;
          if (nx < 0 || nx >= W || ny < 0 || ny >= H || !det.mask[ny * W + nx]) {
            ok = false; break;
          }
        }
      }
      if (!ok) continue;
      const float z = fr.depth[y * W + x];
      if (!std::isfinite(z) || z <= 0.f) continue;
      zs.push_back(z);
      xs.push_back((x - K.cx) * z / K.fx);
      ys.push_back((y - K.cy) * z / K.fy);
    }
  }
  tg.mask_px = static_cast<int>(zs.size());
  if (tg.mask_px < 5) return tg;
  tg.z_e = median_of(zs);
  tg.x_e = median_of(xs);
  tg.y_e = median_of(ys);
  bool use_contact = pl.valid && tg.contact_ok && !tg.cut_bottom &&
                     tg.gz <= kHyMax && std::abs(tg.gz / tg.z_e - 1.0) <= kHyDis;
  const double sx = use_contact ? tg.gx : tg.x_e;
  const double sz = use_contact ? tg.gz : tg.z_e;
  const double dist = std::sqrt(sx * sx + sz * sz);
  if (dist <= 0) return tg;
  const float r = r_class_for(det.cls, use_contact);
  const double cx_ = sx + r * sx / dist;
  const double cz_ = sz + r * sz / dist;
  tg.valid = true;
  tg.method = use_contact ? 2 : 1;
  tg.r_used = r;
  tg.center_x = cx_;
  tg.center_z = cz_;
  tg.wx = fr.pose[0] * cx_ + fr.pose[1] * tg.y_e + fr.pose[2] * cz_ + fr.pose[3];
  tg.wz = fr.pose[8] * cx_ + fr.pose[9] * tg.y_e + fr.pose[10] * cz_ + fr.pose[11];
  return tg;
}

// Theil-Sen velocity from world samples inside the window ending at now.
inline SpeedEst theil_sen(const std::vector<TrackSample>& hist, double now,
                          int track_id) {
  SpeedEst se;
  se.track_id = track_id;
  std::vector<TrackSample> w;
  for (const auto& s : hist) if (s.t > now - kWinS && s.t <= now + 1e-9) w.push_back(s);
  if (static_cast<int>(w.size()) < kMinSamples) return se;
  const double coverage = (w.back().t - w.front().t) / kWinS;
  double max_gap = 0;
  for (size_t i = 1; i < w.size(); ++i) max_gap = std::max(max_gap, w[i].t - w[i - 1].t);
  se.samples = static_cast<int>(w.size());
  se.coverage = coverage;
  se.max_gap_s = max_gap;
  if (coverage < kMinCoverage || max_gap > kMaxGapS) return se;
  std::vector<double> sx, sz;
  for (size_t i = 0; i < w.size(); ++i)
    for (size_t j = i + 1; j < w.size(); ++j) {
      const double dt = w[j].t - w[i].t;
      if (dt <= 1e-9) continue;
      sx.push_back((w[j].x - w[i].x) / dt);
      sz.push_back((w[j].z - w[i].z) / dt);
    }
  se.vx = median_of(sx);
  se.vz = median_of(sz);
  se.speed_mps = std::sqrt(se.vx * se.vx + se.vz * se.vz);
  se.speed_kmh = se.speed_mps * 3.6;
  se.valid = true;
  return se;
}

}  // namespace perception
