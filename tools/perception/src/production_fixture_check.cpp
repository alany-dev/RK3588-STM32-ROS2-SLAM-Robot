// Production-code fixture check for ticket 20.
//
// Reads the deterministic PPFIX1 fixture (ticket 05) and runs the production
// robot_webrtc::av post-processing functions (perception_postprocess) with the
// same pose/geometry conventions as postprocess_reference.py, emitting the
// perception-postprocess-bench-v1 schema so analyze_results.py can compare the
// production port against the NumPy reference and the fixture truth.
//
// Build (host or board):
//   g++ -O2 -std=c++17 -Iapp/src/robot_webrtc/include
//     tools/perception/src/production_fixture_check.cpp
//     app/src/robot_webrtc/src/av/perception/perception_postprocess.cpp
//     app/src/robot_webrtc/src/av/perception/perception_compensation.cpp
//     -o production_fixture_check
// Run:
//   ./production_fixture_check --fixture fixture.bin --out prod.json
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <map>
#include <string>
#include <vector>

#include "robot_webrtc/av/perception/perception_compensation.hpp"
#include "robot_webrtc/av/perception/perception_postprocess.hpp"

namespace
{
using robot_webrtc::av::GridDetection;
using robot_webrtc::av::GridFrame;
using robot_webrtc::av::PlaneEstimate;
using robot_webrtc::av::PostprocessParams;
using robot_webrtc::av::Quatd;
using robot_webrtc::av::RigidTransform;
using robot_webrtc::av::Rng;
using robot_webrtc::av::SpeedEst;
using robot_webrtc::av::Target3D;
using robot_webrtc::av::TrackSample;
using robot_webrtc::av::Vec3d;

struct Det
{
  int track_id = -1;
  int cls = -1;
  float conf = 0.0f;
  float box[4] = {0.0f, 0.0f, 0.0f, 0.0f};
  std::vector<uint8_t> mask;
};

struct Frame
{
  int64_t t_us = 0;
  double pose[16] = {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
  std::vector<Det> dets;
  std::vector<float> depth;
};

bool read_fixture(const std::string & path, std::vector<Frame> & frames, int & W, int & H)
{
  std::ifstream fh(path, std::ios::binary);
  if (!fh) {
    return false;
  }
  char magic[8];
  fh.read(magic, 8);
  if (std::memcmp(magic, "PPFIX1\0\0", 8) != 0) {
    return false;
  }
  int32_t hdr[4];
  fh.read(reinterpret_cast<char *>(hdr), sizeof(hdr));
  const int n_frames = hdr[0];
  W = hdr[1];
  H = hdr[2];
  const int npix = W * H;
  frames.resize(n_frames);
  for (int i = 0; i < n_frames; ++i) {
    Frame & fr = frames[i];
    fh.read(reinterpret_cast<char *>(&fr.t_us), sizeof(fr.t_us));
    fh.read(reinterpret_cast<char *>(fr.pose), sizeof(fr.pose));
    int32_t nd = 0;
    fh.read(reinterpret_cast<char *>(&nd), sizeof(nd));
    fr.dets.resize(nd);
    for (int d = 0; d < nd; ++d) {
      Det & det = fr.dets[d];
      fh.read(reinterpret_cast<char *>(&det.track_id), sizeof(int));
      fh.read(reinterpret_cast<char *>(&det.cls), sizeof(int));
      fh.read(reinterpret_cast<char *>(&det.conf), sizeof(float));
      fh.read(reinterpret_cast<char *>(det.box), sizeof(det.box));
      uint32_t nruns = 0;
      fh.read(reinterpret_cast<char *>(&nruns), sizeof(nruns));
      det.mask.assign(npix, 0);
      size_t pos = 0;
      for (uint32_t r = 0; r < nruns; ++r) {
        uint16_t n = 0;
        uint8_t v = 0;
        fh.read(reinterpret_cast<char *>(&n), 2);
        fh.read(reinterpret_cast<char *>(&v), 1);
        if (pos + n > static_cast<size_t>(npix)) {
          return false;
        }
        std::memset(det.mask.data() + pos, v, n);
        pos += n;
      }
      if (pos != static_cast<size_t>(npix)) {
        return false;
      }
    }
    fr.depth.resize(npix);
    fh.read(reinterpret_cast<char *>(fr.depth.data()), npix * sizeof(float));
    if (!fh) {
      return false;
    }
  }
  return true;
}

Quatd quat_from_matrix_row_major(const double m[16])
{
  // Rotation matrix entries are row-major at m[0..2], m[4..6], m[8..10].
  const double r00 = m[0], r01 = m[1], r02 = m[2];
  const double r10 = m[4], r11 = m[5], r12 = m[6];
  const double r20 = m[8], r21 = m[9], r22 = m[10];
  const double trace = r00 + r11 + r22;
  Quatd q;
  if (trace > 0.0) {
    const double s = std::sqrt(trace + 1.0) * 2.0;
    q.w = 0.25 * s;
    q.x = (r21 - r12) / s;
    q.y = (r02 - r20) / s;
    q.z = (r10 - r01) / s;
  } else if (r00 > r11 && r00 > r22) {
    const double s = std::sqrt(1.0 + r00 - r11 - r22) * 2.0;
    q.w = (r21 - r12) / s;
    q.x = 0.25 * s;
    q.y = (r01 + r10) / s;
    q.z = (r02 + r20) / s;
  } else if (r11 > r22) {
    const double s = std::sqrt(1.0 + r11 - r00 - r22) * 2.0;
    q.w = (r02 - r20) / s;
    q.x = (r01 + r10) / s;
    q.y = 0.25 * s;
    q.z = (r12 + r21) / s;
  } else {
    const double s = std::sqrt(1.0 + r22 - r00 - r11) * 2.0;
    q.w = (r10 - r01) / s;
    q.x = (r02 + r20) / s;
    q.y = (r12 + r21) / s;
    q.z = 0.25 * s;
  }
  return robot_webrtc::av::quat_normalize(q);
}

GridDetection make_grid_det(const Det & det, int W, int H)
{
  GridDetection gd;
  gd.track_id = det.track_id;
  gd.cls = det.cls;
  gd.conf = det.conf;
  for (int i = 0; i < 4; ++i) {
    gd.box[i] = det.box[i];
    gd.box_grid[i] = det.box[i];
  }
  gd.bx0 = std::max(0, static_cast<int>(std::floor(det.box[0])));
  gd.by0 = std::max(0, static_cast<int>(std::floor(det.box[1])));
  gd.bx1 = std::min(W - 1, static_cast<int>(std::floor(det.box[2])));
  gd.by1 = std::min(H - 1, static_cast<int>(std::floor(det.box[3])));
  if (gd.bx1 < gd.bx0 || gd.by1 < gd.by0) {
    gd.bx1 = std::max(gd.bx0, gd.bx1);
    gd.by1 = std::max(gd.by0, gd.by1);
  }
  gd.mask_x0 = gd.bx0;
  gd.mask_y0 = gd.by0;
  gd.mask_w = gd.bx1 - gd.bx0 + 1;
  gd.mask_h = gd.by1 - gd.by0 + 1;
  gd.mask.assign(static_cast<size_t>(gd.mask_w) * gd.mask_h, 0);
  for (int y = 0; y < gd.mask_h; ++y) {
    for (int x = 0; x < gd.mask_w; ++x) {
      const int sy = gd.by0 + y;
      const int sx = gd.bx0 + x;
      if (sx >= 0 && sx < W && sy >= 0 && sy < H) {
        gd.mask[static_cast<size_t>(y) * gd.mask_w + x] =
          det.mask[static_cast<size_t>(sy) * W + sx];
      }
    }
  }
  gd.cut.mask_touch = det.box[0] <= 1.0 || det.box[2] >= W - 2.0 ||
    det.box[1] <= 1.0 || det.box[3] >= H - 2.0;
  return gd;
}

void put_num(std::string & out, double v)
{
  char buf[64];
  std::snprintf(buf, sizeof(buf), "%.9g", std::isfinite(v) ? v : 0.0);
  out += buf;
}

void put_bool(std::string & out, bool v)
{
  out += v ? "true" : "false";
}
}  // namespace

int main(int argc, char ** argv)
{
  std::string fixture;
  std::string out_path = "production_fixture_check.json";
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    if (a == "--fixture" && i + 1 < argc) {
      fixture = argv[++i];
    } else if (a == "--out" && i + 1 < argc) {
      out_path = argv[++i];
    }
  }
  if (fixture.empty()) {
    std::fprintf(stderr, "usage: --fixture FILE [--out FILE]\n");
    return 2;
  }
  std::vector<Frame> frames;
  int W = 0;
  int H = 0;
  if (!read_fixture(fixture, frames, W, H)) {
    std::fprintf(stderr, "failed to read fixture %s\n", fixture.c_str());
    return 1;
  }
  using robot_webrtc::av::estimate_road_plane;
  using robot_webrtc::av::estimate_target_3d;
  using robot_webrtc::av::estimate_theil_sen_speed;
  using robot_webrtc::av::build_dilated_union_mask;

  PostprocessParams params;
  // Fixture world samples are (x, map y, z) with vertical ground axis y;
  // Theil-Sen uses the horizontal x/z axes like the ticket-05 reference.
  params.horizontal_axis_a = 0;
  params.horizontal_axis_b = 2;
  Rng rng;
  std::map<int, std::vector<TrackSample>> history;

  std::string out = "{\"schema\":\"perception-postprocess-bench-v1\",\"frames\":[";
  for (size_t fi = 0; fi < frames.size(); ++fi) {
    const Frame & fr = frames[fi];
    GridFrame gf;
    gf.width = W;
    gf.height = H;
    gf.depth = fr.depth.data();
    gf.intrinsics.valid = true;
    gf.intrinsics.fx = 300.0;
    gf.intrinsics.fy = 300.0;
    gf.intrinsics.cx = static_cast<double>(W) / 2.0;
    gf.intrinsics.cy = static_cast<double>(H) / 2.0;
    gf.intrinsics.width = static_cast<uint32_t>(W);
    gf.intrinsics.height = static_cast<uint32_t>(H);
    gf.map_from_camera.valid = true;
    gf.map_from_camera.translation = Vec3d{fr.pose[3], fr.pose[7], fr.pose[11]};
    gf.map_from_camera.rotation = quat_from_matrix_row_major(fr.pose);

    std::vector<GridDetection> dets;
    dets.reserve(fr.dets.size());
    for (const Det & det : fr.dets) {
      dets.push_back(make_grid_det(det, W, H));
    }
    std::vector<uint8_t> union_mask;
    build_dilated_union_mask(dets, W, H, union_mask);
    const PlaneEstimate plane = estimate_road_plane(gf, union_mask, rng, params);
    const double now_s = static_cast<double>(fr.t_us) / 1e6;
    std::vector<Target3D> targets;
    targets.reserve(dets.size());
    for (const GridDetection & det : dets) {
      Target3D tg = estimate_target_3d(gf, det, plane, params);
      targets.push_back(tg);
      if (tg.valid) {
        history[tg.track_id].push_back(
          TrackSample{now_s, tg.pos_map.x, tg.pos_map.y, tg.pos_map.z});
      }
    }
    std::map<int, SpeedEst> speeds;
    for (const GridDetection & det : dets) {
      auto it = history.find(det.track_id);
      if (it == history.end() || it->second.empty()) {
        continue;
      }
      const SpeedEst speed = estimate_theil_sen_speed(
        it->second, now_s, det.track_id, params);
      if (speed.valid) {
        speeds[det.track_id] = speed;
      }
    }
    if (fi != 0) {
      out.push_back(',');
    }
    out += "{\"i\":" + std::to_string(fi);
    out += ",\"t_us\":" + std::to_string(fr.t_us);
    out += ",\"plane\":{";
    if (plane.valid) {
      out += "\"valid\":true,\"n\":[";
      put_num(out, plane.n[0]);
      out.push_back(',');
      put_num(out, plane.n[1]);
      out.push_back(',');
      put_num(out, plane.n[2]);
      out += "],\"d0\":";
      put_num(out, plane.d0);
      out += ",\"inliers\":" + std::to_string(plane.inliers);
      out += ",\"inlier_ratio\":";
      put_num(out, plane.inlier_ratio);
      out += ",\"residual\":";
      put_num(out, plane.residual);
      out += ",\"candidates\":" + std::to_string(plane.candidates);
    } else {
      out += "\"valid\":false,\"n_candidates\":" + std::to_string(plane.candidates);
    }
    out += "},\"targets\":[";
    for (size_t ti = 0; ti < targets.size(); ++ti) {
      const Target3D & tg = targets[ti];
      if (ti != 0) {
        out.push_back(',');
      }
      out += "{\"track_id\":" + std::to_string(tg.track_id);
      out += ",\"cls\":" + std::to_string(tg.cls);
      out += ",\"valid\":";
      put_bool(out, tg.valid);
      out += ",\"method\":" + std::to_string(tg.method);
      out += ",\"r_used\":";
      put_num(out, tg.r_used);
      out += ",\"contact_ok\":";
      put_bool(out, tg.contact_ok);
      out += ",\"gx\":";
      put_num(out, tg.gx);
      out += ",\"gz\":";
      put_num(out, tg.gz);
      out += ",\"center_x\":";
      put_num(out, tg.pos_camera.x);
      out += ",\"center_z\":";
      put_num(out, tg.pos_camera.z);
      out += ",\"wx\":";
      put_num(out, tg.pos_map.x);
      out += ",\"wz\":";
      put_num(out, tg.pos_map.z);
      out += ",\"cut_bottom\":";
      put_bool(out, tg.cut_bottom);
      out += ",\"cut_left\":";
      put_bool(out, tg.cut_left);
      out += ",\"cut_right\":";
      put_bool(out, tg.cut_right);
      out += ",\"mask_touch\":";
      put_bool(out, tg.mask_touch);
      out += ",\"mask_px\":" + std::to_string(tg.mask_px);
      out += ",\"x_e\":";
      put_num(out, tg.x_e);
      out += ",\"y_e\":";
      put_num(out, tg.y_e);
      out += ",\"z_e\":";
      put_num(out, tg.z_e);
      out.push_back('}');
    }
    out += "],\"speeds\":{";
    bool first_speed = true;
    for (const auto & entry : speeds) {
      const SpeedEst & s = entry.second;
      if (!first_speed) {
        out.push_back(',');
      }
      first_speed = false;
      out += "\"" + std::to_string(entry.first) + "\":{\"valid\":true,\"vx\":";
      put_num(out, s.v.x);
      out += ",\"vz\":";
      put_num(out, s.v.z);
      out += ",\"speed_mps\":";
      put_num(out, s.speed_mps);
      out += ",\"speed_kmh\":";
      put_num(out, s.speed_kmh);
      out += ",\"samples\":" + std::to_string(s.samples);
      out += ",\"coverage\":";
      put_num(out, s.coverage);
      out += ",\"max_gap_s\":";
      put_num(out, s.max_gap_s);
      out.push_back('}');
    }
    out += "}}";
  }
  out += "]}";
  std::ofstream fh(out_path, std::ios::binary);
  if (!fh) {
    std::fprintf(stderr, "cannot write %s\n", out_path.c_str());
    return 1;
  }
  fh << out;
  std::printf("production fixture check: %zu frames -> %s\n", frames.size(), out_path.c_str());
  return 0;
}
