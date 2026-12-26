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

namespace robot_webrtc::av
{
// Small ROS-free geometric types shared by perception post-processing,
// compensation and the av-perception codec.  Camera optical coordinates follow
// the ROS convention: x right, y down, z forward, in metres.

struct Vec3d
{
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
};

// Quaternion x, y, z, w.
struct Quatd
{
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
  double w = 1.0;
};

// A rigid transform (translation + unit quaternion) for a named frame pair;
// semantics are supplied by the caller (map_from_base, base_from_camera, ...).
struct RigidTransform
{
  bool valid = false;
  Vec3d translation;
  Quatd rotation;
};

struct PerceptionIntrinsics
{
  bool valid = false;
  double fx = 0.0;
  double fy = 0.0;
  double cx = 0.0;
  double cy = 0.0;
  uint32_t width = 0;
  uint32_t height = 0;
};

struct DepthValidity
{
  bool valid = false;
  uint32_t valid_pixels = 0;
  uint32_t total_pixels = 0;
  double valid_ratio = 0.0;
};

// Capture and publish-time ego poses plus the camera extrinsic needed to map
// camera optical points into map coordinates.  The AV node fills these from
// TF; core tests inject them directly.
struct PerceptionPoseInputs
{
  // map <- base_link at the capture timestamp (FrameMeta.ros_stamp_ns).
  RigidTransform map_from_base_capture;
  // base_link <- camera optical frame (same extrinsic at capture time).
  RigidTransform base_from_camera;
  // map <- base_link at the publish timestamp (latest available pose).
  RigidTransform map_from_base_publish;
};

struct TargetCutFlags
{
  bool left = false;
  bool right = false;
  bool bottom = false;
  bool mask_touch = false;
};
}  // namespace robot_webrtc::av
