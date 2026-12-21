// Board benchmark for the metric3d-style 3D postprocess (ticket 05).
// Reads the PPFIX1 fixture written by gen_fixture.py, runs postprocess.hpp on
// a single pinned core, emits the per-frame results (parity with
// postprocess_reference.py) and per-stage/per-frame timing percentiles.
//
// Build (board): g++ -O2 -std=c++17 -Wall -Wextra -o postprocess_bench postprocess_bench.cpp
// Run: taskset -c 0 ./postprocess_bench --fixture F.bin --out results.json --reps 20
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <map>
#include <string>
#include <vector>

#include "postprocess.hpp"

namespace perception {

struct Fixture {
  int n_frames = 0, W = 0, H = 0;
  std::vector<Frame> frames;
};

static bool read_fixture(const std::string& path, Fixture& fx) {
  std::ifstream fh(path, std::ios::binary);
  if (!fh) return false;
  char magic[8];
  fh.read(magic, 8);
  if (std::memcmp(magic, "PPFIX1\0\0", 8) != 0) return false;
  int32_t hdr[4];
  fh.read(reinterpret_cast<char*>(hdr), sizeof(hdr));
  fx.n_frames = hdr[0]; fx.W = hdr[1]; fx.H = hdr[2];
  fx.frames.resize(fx.n_frames);
  const int npix = fx.W * fx.H;
  for (int i = 0; i < fx.n_frames; ++i) {
    Frame& fr = fx.frames[i];
    fh.read(reinterpret_cast<char*>(&fr.t_us), sizeof(fr.t_us));
    fh.read(reinterpret_cast<char*>(fr.pose), sizeof(fr.pose));
    int32_t nd = 0;
    fh.read(reinterpret_cast<char*>(&nd), sizeof(nd));
    fr.dets.resize(nd);
    for (int d = 0; d < nd; ++d) {
      Det& det = fr.dets[d];
      fh.read(reinterpret_cast<char*>(&det.track_id), sizeof(int));
      fh.read(reinterpret_cast<char*>(&det.cls), sizeof(int));
      fh.read(reinterpret_cast<char*>(&det.conf), sizeof(float));
      fh.read(reinterpret_cast<char*>(det.box), sizeof(det.box));
      uint32_t nruns = 0;
      fh.read(reinterpret_cast<char*>(&nruns), sizeof(nruns));
      det.mask.assign(npix, 0);
      size_t pos = 0;
      for (uint32_t r = 0; r < nruns; ++r) {
        uint16_t n = 0; uint8_t v = 0;
        fh.read(reinterpret_cast<char*>(&n), 2);
        fh.read(reinterpret_cast<char*>(&v), 1);
        if (pos + n > static_cast<size_t>(npix)) return false;
        std::memset(det.mask.data() + pos, v, n);
        pos += n;
      }
      if (pos != static_cast<size_t>(npix)) return false;
    }
    fr.depth.resize(npix);
    fh.read(reinterpret_cast<char*>(fr.depth.data()), npix * sizeof(float));
    if (!fh) return false;
  }
  return true;
}

struct FrameResult {
  Plane plane;
  std::vector<Target3D> targets;
  std::vector<SpeedEst> speeds;
};

struct StageTimes {
  double union_plane_us = 0;
  double target_us = 0;
  double speed_us = 0;
};

static FrameResult process_frame(const Frame& fr, const Fixture& fx, Rng& rng,
                                 const KIntr& K, StageTimes& st,
                                 std::vector<uint8_t>& union_mask,
                                 std::vector<double>& zs, std::vector<double>& xs,
                                 std::vector<double>& ys) {
  using clock = std::chrono::steady_clock;
  const int W = fx.W, H = fx.H;
  const auto t0 = clock::now();
  // Mask support is confined to each detection box (Ultralytics per-box
  // masks), so the union only scans the box ROI instead of the whole frame.
  union_mask.assign(W * H, 0);
  for (const Det& d : fr.dets) {
    const int x0 = std::max(0, static_cast<int>(std::floor(d.box[0])));
    const int y0 = std::max(0, static_cast<int>(std::floor(d.box[1])));
    const int x1 = std::min(W - 1, static_cast<int>(std::ceil(d.box[2])));
    const int y1 = std::min(H - 1, static_cast<int>(std::ceil(d.box[3])));
    for (int y = y0; y <= y1; ++y) {
      const uint8_t* m = &d.mask[y * W];
      uint8_t* u = &union_mask[y * W];
      for (int x = x0; x <= x1; ++x) u[x] |= m[x];
    }
  }
  // 3x3 dilation on the 1/4 grid (9x9 full-res scaled); horizontal then
  // vertical pass, each restricted to the dilated box ROI.
  std::vector<uint8_t> tmp(W * H, 0);
  std::vector<uint8_t> dilated(W * H, 0);
  int rx0 = W, ry0 = H, rx1 = -1, ry1 = -1;
  for (const Det& d : fr.dets) {
    rx0 = std::min(rx0, std::max(0, static_cast<int>(std::floor(d.box[0])) - 1));
    ry0 = std::min(ry0, std::max(0, static_cast<int>(std::floor(d.box[1])) - 1));
    rx1 = std::max(rx1, std::min(W - 1, static_cast<int>(std::ceil(d.box[2])) + 1));
    ry1 = std::max(ry1, std::min(H - 1, static_cast<int>(std::ceil(d.box[3])) + 1));
  }
  if (rx1 >= rx0) {
    for (int y = ry0; y <= ry1; ++y) {
      const uint8_t* u = &union_mask[y * W];
      uint8_t* t = &tmp[y * W];
      for (int x = rx0; x <= rx1; ++x)
        t[x] = static_cast<uint8_t>(u[x] | (x > 0 ? u[x - 1] : 0) | (x + 1 < W ? u[x + 1] : 0));
    }
    for (int y = ry0; y <= ry1; ++y) {
      const uint8_t* up = y > 0 ? &tmp[(y - 1) * W] : nullptr;
      const uint8_t* cur = &tmp[y * W];
      const uint8_t* dn = y + 1 < H ? &tmp[(y + 1) * W] : nullptr;
      uint8_t* out = &dilated[y * W];
      for (int x = rx0; x <= rx1; ++x)
        out[x] = static_cast<uint8_t>(cur[x] | (up ? up[x] : 0) | (dn ? dn[x] : 0));
    }
  }
  union_mask.swap(dilated);
  FrameResult res;
  res.plane = road_plane(fr, union_mask, W, H, K, rng);
  const auto t1 = clock::now();
  for (const Det& d : fr.dets) res.targets.push_back(target3d(fr, d, res.plane, W, H, K, zs, xs, ys));
  const auto t2 = clock::now();
  (void)t2;
  st.union_plane_us += std::chrono::duration<double, std::micro>(t1 - t0).count();
  st.target_us += std::chrono::duration<double, std::micro>(t2 - t1).count();
  return res;
}

}  // namespace perception

static double pct(std::vector<double> v, double p) {
  if (v.empty()) return 0.0;
  std::sort(v.begin(), v.end());
  double idx = p * (v.size() - 1);
  size_t lo = static_cast<size_t>(idx);
  size_t hi = std::min(v.size() - 1, lo + 1);
  double f = idx - lo;
  return v[lo] * (1 - f) + v[hi] * f;
}

int main(int argc, char** argv) {
  using namespace perception;
  std::string fixture, out_path = "postprocess_bench.json";
  int reps = 20;
  for (int i = 1; i < argc; ++i) {
    std::string a = argv[i];
    if (a == "--fixture" && i + 1 < argc) fixture = argv[++i];
    else if (a == "--out" && i + 1 < argc) out_path = argv[++i];
    else if (a == "--reps" && i + 1 < argc) reps = std::atoi(argv[++i]);
  }
  if (fixture.empty()) { std::fprintf(stderr, "usage: --fixture FILE [--out FILE] [--reps N]\n"); return 2; }
  Fixture fx;
  if (!read_fixture(fixture, fx)) { std::fprintf(stderr, "failed to read fixture\n"); return 1; }
  // Grid intrinsics: full-res f=1200, cx=W/2, cy=H/2 scaled by 1/4.
  KIntr K{300.0, 300.0, fx.W / 2.0, fx.H / 2.0};
  const int W = fx.W, H = fx.H;

  // One full pass: postprocess + per-track world history + Theil-Sen speed.
  // The first pass keeps its results for the parity JSON; the remaining reps
  // passes are timed (RNG resets per pass so every pass does identical work).
  std::vector<FrameResult> results;
  std::vector<uint8_t> union_mask;
  std::vector<double> zs, xs, ys;
  std::vector<double> pass_us;
  StageTimes st_total;
  std::map<int, std::vector<TrackSample>> tracks;
  auto run_pass = [&](bool keep) {
    Rng rng;
    tracks.clear();
    const auto t0 = std::chrono::steady_clock::now();
    for (int i = 0; i < fx.n_frames; ++i) {
      const Frame& fr = fx.frames[i];
      StageTimes st;
      FrameResult res = process_frame(fr, fx, rng, K, st, union_mask, zs, xs, ys);
      const double now = fr.t_us / 1e6;
      for (const Target3D& tg : res.targets)
        if (tg.valid) tracks[tg.track_id].push_back({now, tg.wx, tg.wz});
      const auto ts0 = std::chrono::steady_clock::now();
      for (auto& kv : tracks) {
        SpeedEst se = theil_sen(kv.second, now, kv.first);
        if (se.valid) res.speeds.push_back(se);
      }
      const auto ts1 = std::chrono::steady_clock::now();
      st.speed_us = std::chrono::duration<double, std::micro>(ts1 - ts0).count();
      st_total.union_plane_us += st.union_plane_us;
      st_total.target_us += st.target_us;
      st_total.speed_us += st.speed_us;
      if (keep) results.push_back(std::move(res));
    }
    const auto t1 = std::chrono::steady_clock::now();
    return std::chrono::duration<double, std::micro>(t1 - t0).count();
  };
  run_pass(true);  // parity pass (also warms caches)
  st_total = StageTimes{};
  for (int pass = 0; pass < reps; ++pass) {
    pass_us.push_back(run_pass(false) / fx.n_frames);
  }

  // Write JSON (results + timing).
  FILE* fh = std::fopen(out_path.c_str(), "w");
  if (!fh) { std::fprintf(stderr, "cannot open %s\n", out_path.c_str()); return 1; }
  std::fprintf(fh, "{\n\"schema\": \"perception-postprocess-bench-v1\",\n");
  std::fprintf(fh, "\"grid\": [%d, %d], \"K\": [%.1f, %.1f, %.1f, %.1f],\n", W, H, K.fx, K.fy, K.cx, K.cy);
  std::fprintf(fh, "\"params\": {\"ransac_points\": %d, \"ransac_iters\": %d, \"tol\": %.3f, \"max_z\": %.1f, "
               "\"hy_max\": %.1f, \"hy_dis\": %.2f, \"win_s\": %.1f, \"min_samples\": %d, "
               "\"min_coverage\": %.2f, \"max_gap_s\": %.2f},\n",
               kRansacPoints, kRansacIters, kRansacTol, kMaxZ, kHyMax, kHyDis, kWinS,
               kMinSamples, kMinCoverage, kMaxGapS);
  std::fprintf(fh, "\"timing\": {\"passes\": %d, \"frames_per_pass\": %d, \"per_frame_us\": "
               "{\"p50\": %.3f, \"p95\": %.3f, \"p99\": %.3f, \"mean\": %.3f, \"max\": %.3f}, "
               "\"stages_us_per_frame\": {\"union_plane\": %.3f, \"targets\": %.3f, \"speed\": %.3f}},\n",
               reps, fx.n_frames, pct(pass_us, 0.50), pct(pass_us, 0.95), pct(pass_us, 0.99),
               [&]{ double s=0; for(double v:pass_us) s+=v; return pass_us.empty()?0.0:s/pass_us.size(); }(),
               pass_us.empty()?0.0:*std::max_element(pass_us.begin(), pass_us.end()),
               st_total.union_plane_us / (reps * fx.n_frames),
               st_total.target_us / (reps * fx.n_frames),
               st_total.speed_us / (reps * fx.n_frames));
  std::fprintf(fh, "\"frames\": [\n");
  for (int i = 0; i < static_cast<int>(results.size()); ++i) {
    const FrameResult& r = results[i];
    std::fprintf(fh, " {\"i\": %d, \"t_us\": %lld, \"plane\": {\"valid\": %s", i,
                 static_cast<long long>(fx.frames[i].t_us), r.plane.valid ? "true" : "false");
    if (r.plane.valid)
      std::fprintf(fh, ", \"n\": [%.12g, %.12g, %.12g], \"d0\": %.12g, \"inliers\": %d, \"inlier_ratio\": %.6g, \"residual\": %.6g",
                   r.plane.n[0], r.plane.n[1], r.plane.n[2], r.plane.d0, r.plane.inliers,
                   r.plane.inlier_ratio, r.plane.residual);
    else
      std::fprintf(fh, ", \"n_candidates\": %d", r.plane.candidates);
    std::fprintf(fh, "}, \"targets\": [");
    for (size_t t = 0; t < r.targets.size(); ++t) {
      const Target3D& tg = r.targets[t];
      if (t) std::fprintf(fh, ", ");
      std::fprintf(fh, "{\"track_id\": %d, \"cls\": %d, \"valid\": %s, \"method\": %d, \"r_used\": %.2f, "
                   "\"contact_ok\": %s, \"gx\": %.6g, \"gz\": %.6g, \"center_x\": %.6g, \"center_z\": %.6g, "
                   "\"wx\": %.6g, \"wz\": %.6g, \"cut_bottom\": %s, \"cut_left\": %s, \"cut_right\": %s, "
                   "\"mask_px\": %d, \"x_e\": %.6g, \"y_e\": %.6g, \"z_e\": %.6g}",
                   tg.track_id, tg.cls, tg.valid ? "true" : "false", tg.method, tg.r_used,
                   tg.contact_ok ? "true" : "false", tg.gx, tg.gz, tg.center_x, tg.center_z,
                   tg.wx, tg.wz, tg.cut_bottom ? "true" : "false", tg.cut_left ? "true" : "false",
                   tg.cut_right ? "true" : "false", tg.mask_px, tg.x_e, tg.y_e, tg.z_e);
    }
    std::fprintf(fh, "], \"speeds\": {");
    for (size_t s = 0; s < r.speeds.size(); ++s) {
      const SpeedEst& se = r.speeds[s];
      if (s) std::fprintf(fh, ", ");
      std::fprintf(fh, "\"%d\": {\"valid\": true, \"vx\": %.9g, \"vz\": %.9g, \"speed_mps\": %.9g, "
                   "\"speed_kmh\": %.9g, \"samples\": %d, \"coverage\": %.6g, \"max_gap_s\": %.6g}",
                   se.track_id, se.vx, se.vz, se.speed_mps, se.speed_kmh, se.samples,
                   se.coverage, se.max_gap_s);
    }
    std::fprintf(fh, "}}%s\n", i + 1 == static_cast<int>(results.size()) ? "" : ",");
  }
  std::fprintf(fh, "]}\n");
  std::fclose(fh);
  std::printf("per_frame p50=%.3f p95=%.3f mean=%.3f us -> %s\n",
              pct(pass_us, 0.50), pct(pass_us, 0.95),
              [&]{ double s=0; for(double v:pass_us) s+=v; return pass_us.empty()?0.0:s/pass_us.size(); }(),
              out_path.c_str());
  return 0;
}
