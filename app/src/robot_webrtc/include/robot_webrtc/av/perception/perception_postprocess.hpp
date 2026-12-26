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
#pragma once

#include <cstdint>
#include <vector>

#include "robot_webrtc/av/perception/perception_types.hpp"

namespace robot_webrtc::av
{
// metric3d-style 3D post-processing ported from tools/perception (ticket 05).
// All coordinates operate on the shared fusion grid (default 1/4 of the
// stabilized frame: 384x216 from 1536x864) with grid-scaled intrinsics.
struct PostprocessParams
{
  int horizon_offset = 8;
  int ransac_points = 600;
  int ransac_iters = 80;
  double ransac_tol = 0.08;
  double max_z = 30.0;
  int min_candidates = 100;
  int min_inlier_points = 100;
  int min_plane_inliers = 50;
  double normal_cos_min = 0.9063077870366499;  // cos(25 deg)
  double hy_max = 40.0;
  double hy_dis = 0.5;
  int erode_radius = 1;
  int cut_margin = 1;
  double speed_window_s = 3.0;
  int speed_min_samples = 6;
  double speed_min_coverage = 0.8;
  double speed_max_gap_s = 0.7;
  double speed_max_range_m = 40.0;
  double moving_threshold_mps = 1.389;  // 5 km/h reference; per-class later
  // Map axes treated as the horizontal ground plane for velocity estimation
  // (ROS map: x/y; the ticket-05 synthetic fixture uses x/z).
  int horizontal_axis_a = 0;
  int horizontal_axis_b = 1;
};

struct Rng
{
  uint64_t state = 0x9E3779B97F4A7C15ULL;
  uint64_t next()
  {
    state = state * 6364136223846793005ULL + 1442695040888963407ULL;
    return state >> 33;
  }
  int below(int n) {return static_cast<int>(next() % static_cast<uint64_t>(n));}
};

struct GridFrame
{
  int width = 0;
  int height = 0;
  const float * depth = nullptr;
  PerceptionIntrinsics intrinsics;  // grid-scaled fx/fy/cx/cy
  RigidTransform map_from_camera;  // capture-time camera -> map
};

// A 2D detection mapped into the fusion grid.  The binary mask is cropped to
// (mask_x0, mask_y0, mask_w, mask_h) in grid coordinates and holds 0/1.
struct GridDetection
{
  int track_id = -1;
  int cls = -1;
  float conf = 0.0f;
  double box[4] = {0.0, 0.0, 0.0, 0.0};      // image coords (stabilized frame)
  double box_grid[4] = {0.0, 0.0, 0.0, 0.0};  // grid coords (continuous)
  int bx0 = 0, by0 = 0, bx1 = -1, by1 = -1;   // clipped grid box
  int mask_x0 = 0, mask_y0 = 0, mask_w = 0, mask_h = 0;
  std::vector<uint8_t> mask;
  TargetCutFlags cut;
};

struct PlaneEstimate
{
  bool valid = false;
  double n[3] = {0.0, -1.0, 0.0};
  double d0 = 0.0;
  int inliers = 0;
  double inlier_ratio = 0.0;
  double residual = 0.0;
  int candidates = 0;
};

struct Target3D
{
  int track_id = -1;
  int cls = -1;
  bool valid = false;
  int method = 0;  // 0 none, 1 mask depth, 2 hybrid contact
  bool contact_ok = false;
  bool cut_bottom = false, cut_left = false, cut_right = false, mask_touch = false;
  float r_used = 0.0f;
  double gx = 0.0, gz = 0.0;
  // Target centre in camera optical coordinates and map coordinates.
  Vec3d pos_camera;
  Vec3d pos_map;
  double x_e = 0.0, y_e = 0.0, z_e = 0.0;
  int mask_px = 0;
};

struct TrackSample
{
  double t = 0.0;
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
};

struct SpeedEst
{
  bool valid = false;
  int track_id = -1;
  Vec3d v;
  double speed_mps = 0.0;
  double speed_kmh = 0.0;
  double sigma_mps = 0.0;
  int samples = 0;
  double coverage = 0.0;
  double max_gap_s = 0.0;
};

// Build the 3x3-dilated union of all detection masks inside their box ROIs
// (the road plane excludes these pixels).
void build_dilated_union_mask(
  const std::vector<GridDetection> & detections, int width, int height,
  std::vector<uint8_t> & out);

PlaneEstimate estimate_road_plane(
  const GridFrame & frame, const std::vector<uint8_t> & union_mask, Rng & rng,
  const PostprocessParams & params = PostprocessParams{});

Target3D estimate_target_3d(
  const GridFrame & frame, const GridDetection & detection,
  const PlaneEstimate & plane, const PostprocessParams & params = PostprocessParams{});

SpeedEst estimate_theil_sen_speed(
  const std::vector<TrackSample> & history, double now_s, int track_id,
  const PostprocessParams & params = PostprocessParams{});

double r_class_for(int cls, bool hybrid);

const char * surface_method_name(int method);
int class_vmax_mps(int cls);
int class_amax_mps2(int cls);
const char * class_name(int cls);
bool is_dynamic_class(int cls);
}  // namespace robot_webrtc::av
