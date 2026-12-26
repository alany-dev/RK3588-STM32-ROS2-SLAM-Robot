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

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "robot_webrtc/av/perception/perception_compensation.hpp"
#include "robot_webrtc/av/perception/perception_types.hpp"

namespace robot_webrtc::av
{
// Wire contract schema version 1 for the AV "av-perception" DataChannel.
// Every message is a little-endian u32 payload length followed by a 64-byte
// fixed header, a JSON metadata block, a uint16 millimetre depth array
// (<=192x108) and an RLE mask blob.  The total message is <= 64 KB; oversized
// results are degraded explicitly in a deterministic order (masks of lowest
// confidence first, then depth downsampling, then lowest-confidence objects)
// and the degradation is visible in the header flags and metadata.

constexpr uint16_t kPerceptionSchemaVersion = 1;
constexpr size_t kPerceptionHeaderBytes = 64;
constexpr size_t kPerceptionDefaultMaxBytes = 65536;
constexpr uint32_t kPerceptionMagic = 0x50435052u;  // "RPCP" little-endian bytes R P C P

enum PerceptionFlag : uint16_t
{
  kPerceptionFlagDepthValid = 1u << 0,
  kPerceptionFlagSegValid = 1u << 1,
  kPerceptionFlagPlaneValid = 1u << 2,
  kPerceptionFlagCapturePoseValid = 1u << 3,
  kPerceptionFlagPublishPoseValid = 1u << 4,
  kPerceptionFlagKValid = 1u << 5,
  kPerceptionFlagDegraded = 1u << 6,
  kPerceptionFlagDepthDownsampled = 1u << 7,
  kPerceptionFlagMasksDropped = 1u << 8,
  kPerceptionFlagObjectsDropped = 1u << 9,
  kPerceptionFlagEisValid = 1u << 10,
};

struct PerceptionHeader
{
  uint32_t magic = kPerceptionMagic;
  uint16_t schema_version = kPerceptionSchemaVersion;
  uint16_t flags = 0;
  uint64_t frame_id = 0;
  uint64_t capture_ts_us = 0;
  uint64_t fusion_ts_us = 0;
  uint64_t publish_ts_us = 0;
  uint32_t metadata_bytes = 0;
  uint32_t depth_bytes = 0;
  uint16_t depth_width = 0;
  uint16_t depth_height = 0;
  uint16_t object_count = 0;
  uint16_t mask_count = 0;
  uint32_t mask_bytes = 0;
  uint32_t payload_bytes = 0;
};

struct PerceptionMaskMessage
{
  bool present = false;
  std::string space = "model";
  int x0 = 0;
  int y0 = 0;
  int w = 0;
  int h = 0;
  std::vector<uint8_t> data;  // w*h, 0/1
};

struct PerceptionObjectMessage
{
  int track_id = 0;
  int class_id = -1;
  std::string class_name = "unknown";
  float confidence = 0.0f;
  std::string state = "active";
  double age_ms = 0.0;
  double time_since_update_ms = 0.0;
  int hits = 0;
  double box[4] = {0.0, 0.0, 0.0, 0.0};
  PerceptionMaskMessage mask;
  int mask_px = 0;
  double r_class_used = 0.0;
  bool has_3d = false;
  double pos_sigma_m = 0.5;
  double z_depth_m = 0.0;
  std::string surface_method = "none";
  TargetCutFlags cut;
  Vec3d pos_cam_capture;
  Vec3d pos_map_capture;
  Vec3d vel_world;
  double speed_mps = 0.0;
  std::string vel_state = "none";
  int vel_samples = 0;
  double vel_coverage = 0.0;
  double vel_age_ms = 0.0;
  double vel_sigma_mps = 0.0;
  double vel_window_s = 3.0;
  double vel_last_update_ts_s = 0.0;
  bool moving = false;
  double moving_threshold_mps = 1.389;
  double v_max_prior_mps = 5.0;
  double a_max_prior_mps2 = 3.0;
  std::string comp_mode = "none";
  double align_target_ts_s = 0.0;
  double decay_factor = 1.0;
  Vec3d pred_pos_map;
  Vec3d pred_pos_base_link;
  double pred_pixel[2] = {0.0, 0.0};
  double pred_residual_sigma_m = 0.0;
  double pred_residual_px = 0.0;
  bool pred_budget_ok = false;
  double predict_valid_until_ts_s = 0.0;
  std::string gate = "hide";
  bool out_of_fov = false;
  bool occluded = false;
  bool live_draw = false;
  std::string omit_reason = "";
};

struct PerceptionPlaneMessage
{
  bool valid = false;
  double n[3] = {0.0, -1.0, 0.0};
  double d0 = 0.0;
  double camera_height_m = 0.0;
  double inlier_ratio = 0.0;
  double residual_m = 0.0;
  int inliers = 0;
  int candidates = 0;
  std::string method = "none";
};

struct PerceptionEgoMessage
{
  bool valid = false;
  std::string frame_id = "map";
  Vec3d position;
  Quatd quaternion;
};

struct PerceptionEisMessage
{
  bool valid = false;
  float virtual_rotation[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1};
  int crop_x = 0;
  int crop_y = 0;
  int crop_width = 0;
  int crop_height = 0;
  int lookahead_frames = 0;
  std::string calibration_version;
};

struct PerceptionSegMessage
{
  bool valid = false;
  uint32_t input_width = 640;
  uint32_t input_height = 640;
  std::string mode = "letterbox";
  uint32_t image_width = 0;
  uint32_t image_height = 0;
  uint32_t resized_width = 0;
  uint32_t resized_height = 0;
  int pad_left = 0;
  int pad_top = 0;
};

struct PerceptionKMessage
{
  bool valid = false;
  PerceptionIntrinsics intrinsics;
  std::string source = "none";
  std::string calibration_version;
};

struct PerceptionDepthMessage
{
  bool valid = false;
  uint64_t frame_id = 0;
  double age_ms = 0.0;
  uint16_t width = 0;
  uint16_t height = 0;
  uint32_t input_width = 640;
  uint32_t input_height = 480;
  std::string mode = "stretch";
  std::vector<uint16_t> mm;
};

struct PerceptionMessage
{
  uint64_t frame_id = 0;
  int64_t capture_ts_ns = 0;
  int64_t fusion_ts_ns = 0;
  int64_t publish_ts_ns = 0;
  bool seg_valid = false;
  bool depth_valid = false;
  uint64_t depth_frame_id = 0;
  double depth_age_ms = 0.0;
  PerceptionSegMessage seg;
  PerceptionKMessage k;
  PerceptionEisMessage eis;
  PerceptionDepthMessage depth;
  PerceptionPlaneMessage plane;
  PerceptionEgoMessage ego_capture;
  PerceptionEgoMessage ego_publish;
  bool base_from_camera_valid = false;
  Vec3d base_from_camera_t;
  Quatd base_from_camera_q;
  std::string comp_mode = "none";
  CompensationPolicy policy;
  double velocity_window_s = 3.0;
  std::vector<PerceptionObjectMessage> objects;
};

struct PerceptionSerializeLimits
{
  size_t max_bytes = kPerceptionDefaultMaxBytes;
  size_t max_depth_width = 192;
  size_t max_depth_height = 108;
  size_t min_depth_width = 24;
  size_t min_depth_height = 14;
};

struct PerceptionSerializationResult
{
  bool ok = false;
  std::string error;
  std::vector<uint8_t> bytes;
  bool degraded = false;
  bool masks_dropped = false;
  bool objects_dropped = false;
  bool depth_downsampled = false;
  uint32_t masks_dropped_count = 0;
  uint32_t objects_dropped_count = 0;
  uint16_t depth_width = 0;
  uint16_t depth_height = 0;
  uint16_t object_count = 0;
  uint16_t mask_count = 0;
  size_t payload_bytes = 0;
};

// Serializes the message, degrading content until the length-prefixed binary
// message fits max_bytes.  Returns ok=false only when even the minimal header
// and metadata cannot fit (max_bytes too small).
void serialize_perception_message(
  const PerceptionMessage & message, const PerceptionSerializeLimits & limits,
  PerceptionSerializationResult & result);

// Parses and validates the 4-byte length prefix and 64-byte header.  Returns
// false for truncated/oversized/invalid-schema inputs.
bool parse_perception_header(
  const uint8_t * data, size_t size, PerceptionHeader & header, size_t & payload_offset);

// RLE helpers used for masks: (varint run_length, varint value) pairs.
void append_varint(std::string & out, uint64_t value);
bool read_varint(const uint8_t * data, size_t size, size_t & pos, uint64_t & value);
std::vector<uint8_t> rle_encode_mask(const uint8_t * mask, size_t count);
bool rle_decode_mask(
  const uint8_t * data, size_t size, size_t count, std::vector<uint8_t> & out);
}  // namespace robot_webrtc::av
