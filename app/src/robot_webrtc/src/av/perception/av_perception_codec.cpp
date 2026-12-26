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
#include "robot_webrtc/av/perception/av_perception_codec.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>

#include "robot_webrtc/common/json/json_object.hpp"

namespace robot_webrtc::av
{
namespace
{
void put_u16(std::vector<uint8_t> & out, uint16_t v)
{
  out.push_back(static_cast<uint8_t>(v & 0xffu));
  out.push_back(static_cast<uint8_t>((v >> 8) & 0xffu));
}

void put_u32(std::vector<uint8_t> & out, uint32_t v)
{
  for (int i = 0; i < 4; ++i) {
    out.push_back(static_cast<uint8_t>((v >> (8 * i)) & 0xffu));
  }
}

void put_u64(std::vector<uint8_t> & out, uint64_t v)
{
  for (int i = 0; i < 8; ++i) {
    out.push_back(static_cast<uint8_t>((v >> (8 * i)) & 0xffu));
  }
}

uint16_t get_u16(const uint8_t * p)
{
  return static_cast<uint16_t>(p[0]) | (static_cast<uint16_t>(p[1]) << 8);
}

uint32_t get_u32(const uint8_t * p)
{
  return static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8) |
         (static_cast<uint32_t>(p[2]) << 16) | (static_cast<uint32_t>(p[3]) << 24);
}

uint64_t get_u64(const uint8_t * p)
{
  uint64_t v = 0;
  for (int i = 0; i < 8; ++i) {
    v |= static_cast<uint64_t>(p[i]) << (8 * i);
  }
  return v;
}

void append_quoted(std::string & out, const std::string & value)
{
  common::json_escape_into(out, value);
}

void append_number(std::string & out, double value, int precision)
{
  if (!std::isfinite(value)) {
    value = 0.0;
  }
  char buf[64];
  std::snprintf(buf, sizeof(buf), "%.*f", precision, value);
  out += buf;
}

void append_bool(std::string & out, bool value)
{
  out += value ? "true" : "false";
}

void append_vec3(std::string & out, const Vec3d & v, int precision = 4)
{
  out.push_back('[');
  append_number(out, v.x, precision);
  out.push_back(',');
  append_number(out, v.y, precision);
  out.push_back(',');
  append_number(out, v.z, precision);
  out.push_back(']');
}

void append_quat(std::string & out, const Quatd & q, int precision = 6)
{
  out.push_back('[');
  append_number(out, q.x, precision);
  out.push_back(',');
  append_number(out, q.y, precision);
  out.push_back(',');
  append_number(out, q.z, precision);
  out.push_back(',');
  append_number(out, q.w, precision);
  out.push_back(']');
}

void append_matrix9(std::string & out, const float m[9])
{
  out.push_back('[');
  for (int i = 0; i < 9; ++i) {
    if (i) {
      out.push_back(',');
    }
    append_number(out, static_cast<double>(m[i]), 6);
  }
  out.push_back(']');
}

void append_ego(std::string & out, const PerceptionEgoMessage & ego)
{
  out += "{\"valid\":";
  append_bool(out, ego.valid);
  out += ",\"frame_id\":";
  append_quoted(out, ego.frame_id);
  out += ",\"position\":";
  append_vec3(out, ego.position);
  out += ",\"quaternion\":";
  append_quat(out, ego.quaternion);
  out.push_back('}');
}

uint64_t ts_us(int64_t ts_ns)
{
  return ts_ns <= 0 ? 0 : static_cast<uint64_t>(ts_ns / 1000);
}

std::vector<uint16_t> halve_depth(
  const std::vector<uint16_t> & src, int w, int h, int & out_w, int & out_h)
{
  out_w = std::max(1, w / 2);
  out_h = std::max(1, h / 2);
  std::vector<uint16_t> out(static_cast<size_t>(out_w) * out_h, 0);
  for (int y = 0; y < out_h; ++y) {
    for (int x = 0; x < out_w; ++x) {
      uint64_t sum = 0;
      int n = 0;
      for (int dy = 0; dy < 2; ++dy) {
        for (int dx = 0; dx < 2; ++dx) {
          const int sx = std::min(w - 1, x * 2 + dx);
          const int sy = std::min(h - 1, y * 2 + dy);
          const uint16_t v = src[static_cast<size_t>(sy) * w + sx];
          if (v != 0) {
            sum += v;
            n++;
          }
        }
      }
      out[static_cast<size_t>(y) * out_w + x] = n > 0 ?
        static_cast<uint16_t>(sum / static_cast<uint64_t>(n)) : 0;
    }
  }
  return out;
}

std::vector<uint16_t> resample_depth(
  const std::vector<uint16_t> & src, int w, int h, int out_w, int out_h)
{
  std::vector<uint16_t> out(static_cast<size_t>(out_w) * out_h, 0);
  if (w <= 0 || h <= 0 || out_w <= 0 || out_h <= 0) {
    return out;
  }
  for (int y = 0; y < out_h; ++y) {
    const int sy = std::min(
      h - 1, static_cast<int>(
        (y + 0.5) * static_cast<double>(h) / out_h));
    for (int x = 0; x < out_w; ++x) {
      const int sx = std::min(
        w - 1, static_cast<int>(
          (x + 0.5) * static_cast<double>(w) / out_w));
      out[static_cast<size_t>(y) * out_w + x] = src[static_cast<size_t>(sy) * w + sx];
    }
  }
  return out;
}
}  // namespace

void append_varint(std::string & out, uint64_t value)
{
  do {
    uint8_t byte = static_cast<uint8_t>(value & 0x7fu);
    value >>= 7;
    if (value != 0) {
      byte |= 0x80u;
    }
    out.push_back(static_cast<char>(byte));
  } while (value != 0);
}

bool read_varint(const uint8_t * data, size_t size, size_t & pos, uint64_t & value)
{
  value = 0;
  int shift = 0;
  while (pos < size) {
    const uint8_t byte = data[pos++];
    value |= static_cast<uint64_t>(byte & 0x7fu) << shift;
    if ((byte & 0x80u) == 0) {
      return true;
    }
    shift += 7;
    if (shift > 63) {
      return false;
    }
  }
  return false;
}

std::vector<uint8_t> rle_encode_mask(const uint8_t * mask, size_t count)
{
  std::string out;
  if (!mask || count == 0) {
    return {};
  }
  uint8_t current = mask[0] ? 1 : 0;
  uint64_t run = 0;
  for (size_t i = 0; i < count; ++i) {
    const uint8_t v = mask[i] ? 1 : 0;
    if (v == current) {
      run++;
    } else {
      append_varint(out, run);
      append_varint(out, current);
      current = v;
      run = 1;
    }
  }
  append_varint(out, run);
  append_varint(out, current);
  return std::vector<uint8_t>(out.begin(), out.end());
}

bool rle_decode_mask(
  const uint8_t * data, size_t size, size_t count, std::vector<uint8_t> & out)
{
  out.assign(count, 0);
  size_t pos = 0;
  size_t filled = 0;
  while (pos < size) {
    uint64_t run = 0;
    uint64_t value = 0;
    if (!read_varint(data, size, pos, run) || !read_varint(data, size, pos, value)) {
      return false;
    }
    if (value > 1 || run > count || filled + run > count) {
      return false;
    }
    std::memset(out.data() + filled, static_cast<int>(value), static_cast<size_t>(run));
    filled += static_cast<size_t>(run);
  }
  return filled == count;
}

void serialize_perception_message(
  const PerceptionMessage & message, const PerceptionSerializeLimits & limits,
  PerceptionSerializationResult & result)
{
  result = PerceptionSerializationResult{};
  if (limits.max_bytes < 4 + kPerceptionHeaderBytes + 512) {
    result.error = "max_bytes too small for perception header";
    return;
  }
  struct BuildState
  {
    std::vector<std::vector<uint8_t>> encoded_masks;
    std::vector<bool> include_mask;
    std::vector<bool> include_object;
    std::vector<uint16_t> depth;
    int depth_w = 0;
    int depth_h = 0;
    bool depth_present = false;
    bool depth_downsampled = false;
    uint32_t masks_dropped = 0;
    uint32_t objects_dropped = 0;
    bool degraded = false;
  } state;

  const size_t n_objects = message.objects.size();
  state.encoded_masks.resize(n_objects);
  state.include_mask.assign(n_objects, false);
  state.include_object.assign(n_objects, true);
  for (size_t i = 0; i < n_objects; ++i) {
    const PerceptionObjectMessage & obj = message.objects[i];
    if (obj.mask.present && obj.mask.w > 0 && obj.mask.h > 0 &&
      obj.mask.data.size() >= static_cast<size_t>(obj.mask.w) * obj.mask.h)
    {
      state.encoded_masks[i] = rle_encode_mask(
        obj.mask.data.data(), static_cast<size_t>(obj.mask.w) * obj.mask.h);
      state.include_mask[i] = !state.encoded_masks[i].empty();
    }
  }

  if (message.depth.valid && !message.depth.mm.empty() &&
    message.depth.width > 0 && message.depth.height > 0)
  {
    int w = message.depth.width;
    int h = message.depth.height;
    state.depth = message.depth.mm;
    state.depth_present = true;
    while (w > static_cast<int>(limits.max_depth_width) ||
      h > static_cast<int>(limits.max_depth_height))
    {
      int nw = 0;
      int nh = 0;
      state.depth = halve_depth(state.depth, w, h, nw, nh);
      w = nw;
      h = nh;
      state.depth_downsampled = true;
      if (w <= 1 && h <= 1) {
        break;
      }
    }
    if (w > static_cast<int>(limits.max_depth_width) ||
      h > static_cast<int>(limits.max_depth_height))
    {
      const int nw = static_cast<int>(limits.max_depth_width);
      const int nh = static_cast<int>(limits.max_depth_height);
      state.depth = resample_depth(state.depth, w, h, nw, nh);
      w = nw;
      h = nh;
      state.depth_downsampled = true;
    }
    state.depth_w = w;
    state.depth_h = h;
  }

  auto build_bytes = [&]() -> std::vector<uint8_t> {
      // Mask offsets and blob.
      std::vector<uint32_t> mask_offsets(n_objects, 0);
      std::vector<uint32_t> mask_lengths(n_objects, 0);
      std::vector<uint8_t> mask_blob;
      uint16_t mask_count = 0;
      for (size_t i = 0; i < n_objects; ++i) {
        if (!state.include_object[i] || !state.include_mask[i]) {
          continue;
        }
        mask_offsets[i] = static_cast<uint32_t>(mask_blob.size());
        mask_lengths[i] = static_cast<uint32_t>(state.encoded_masks[i].size());
        mask_blob.insert(
          mask_blob.end(), state.encoded_masks[i].begin(), state.encoded_masks[i].end());
        mask_count++;
      }
      std::string meta;
      meta.reserve(2048 + n_objects * 512);
      meta += "{";
      meta += "\"schema\":\"av-perception\",\"schema_version\":";
      meta += std::to_string(kPerceptionSchemaVersion);
      meta += ",\"frame_id\":" + std::to_string(message.frame_id);
      meta += ",\"capture_ts_us\":" + std::to_string(ts_us(message.capture_ts_ns));
      meta += ",\"fusion_ts_us\":" + std::to_string(ts_us(message.fusion_ts_ns));
      meta += ",\"publish_ts_us\":" + std::to_string(ts_us(message.publish_ts_ns));
      meta += ",\"depth_valid\":";
      append_bool(meta, message.depth_valid && state.depth_present);
      meta += ",\"depth_frame_id\":" + std::to_string(
        message.depth_valid && state.depth_present ? message.depth_frame_id : 0);
      meta += ",\"depth_age_ms\":";
      append_number(meta, message.depth_age_ms, 2);
      meta += ",\"comp_mode\":";
      append_quoted(meta, message.comp_mode);

      meta += ",\"seg\":{\"valid\":";
      append_bool(meta, message.seg_valid);
      meta += ",\"input_width\":" + std::to_string(message.seg.input_width);
      meta += ",\"input_height\":" + std::to_string(message.seg.input_height);
      meta += ",\"mode\":";
      append_quoted(meta, message.seg.mode);
      meta += ",\"image_width\":" + std::to_string(message.seg.image_width);
      meta += ",\"image_height\":" + std::to_string(message.seg.image_height);
      meta += ",\"resized_width\":" + std::to_string(message.seg.resized_width);
      meta += ",\"resized_height\":" + std::to_string(message.seg.resized_height);
      meta += ",\"pad_left\":" + std::to_string(message.seg.pad_left);
      meta += ",\"pad_top\":" + std::to_string(message.seg.pad_top);
      meta += "}";

      meta += ",\"k\":{\"valid\":";
      append_bool(meta, message.k.valid && message.k.intrinsics.valid);
      meta += ",\"fx\":";
      append_number(meta, message.k.intrinsics.fx, 3);
      meta += ",\"fy\":";
      append_number(meta, message.k.intrinsics.fy, 3);
      meta += ",\"cx\":";
      append_number(meta, message.k.intrinsics.cx, 3);
      meta += ",\"cy\":";
      append_number(meta, message.k.intrinsics.cy, 3);
      meta += ",\"width\":" + std::to_string(message.k.intrinsics.width);
      meta += ",\"height\":" + std::to_string(message.k.intrinsics.height);
      meta += ",\"source\":";
      append_quoted(meta, message.k.source);
      meta += ",\"calibration_version\":";
      append_quoted(meta, message.k.calibration_version);
      meta += "}";

      meta += ",\"eis\":{\"valid\":";
      append_bool(meta, message.eis.valid);
      meta += ",\"enabled\":";
      append_bool(meta, message.eis.valid);
      meta += ",\"lookahead_frames\":" + std::to_string(message.eis.lookahead_frames);
      meta += ",\"virtual_rotation\":";
      append_matrix9(meta, message.eis.virtual_rotation);
      meta += ",\"source_crop\":[";
      meta += std::to_string(message.eis.crop_x) + "," +
        std::to_string(message.eis.crop_y) + "," +
        std::to_string(message.eis.crop_width) + "," +
        std::to_string(message.eis.crop_height) + "]";
      meta += ",\"calibration_version\":";
      append_quoted(meta, message.eis.calibration_version);
      meta += "}";

      meta += ",\"depth\":{\"valid\":";
      append_bool(meta, message.depth_valid && state.depth_present);
      meta += ",\"frame_id\":" + std::to_string(
        message.depth_valid && state.depth_present ? message.depth_frame_id : 0);
      meta += ",\"input_width\":" + std::to_string(message.depth.input_width);
      meta += ",\"input_height\":" + std::to_string(message.depth.input_height);
      meta += ",\"mode\":";
      append_quoted(meta, message.depth.mode);
      meta += ",\"age_ms\":";
      append_number(meta, message.depth_age_ms, 2);
      meta += ",\"width\":" + std::to_string(state.depth_present ? state.depth_w : 0);
      meta += ",\"height\":" + std::to_string(state.depth_present ? state.depth_h : 0);
      meta += ",\"unit\":\"mm\",\"scale_m\":0.001,\"downsampled\":";
      append_bool(meta, state.depth_downsampled);
      meta += "}";

      meta += ",\"plane\":{\"valid\":";
      append_bool(meta, message.plane.valid);
      meta += ",\"n\":[";
      append_number(meta, message.plane.n[0], 6);
      meta.push_back(',');
      append_number(meta, message.plane.n[1], 6);
      meta.push_back(',');
      append_number(meta, message.plane.n[2], 6);
      meta += "],\"d0\":";
      append_number(meta, message.plane.d0, 6);
      meta += ",\"camera_height_m\":";
      append_number(meta, message.plane.camera_height_m, 6);
      meta += ",\"inlier_ratio\":";
      append_number(meta, message.plane.inlier_ratio, 4);
      meta += ",\"residual_m\":";
      append_number(meta, message.plane.residual_m, 6);
      meta += ",\"inliers\":" + std::to_string(message.plane.inliers);
      meta += ",\"candidates\":" + std::to_string(message.plane.candidates);
      meta += ",\"method\":";
      append_quoted(meta, message.plane.method);
      meta += "}";

      meta += ",\"ego\":{\"capture\":";
      append_ego(meta, message.ego_capture);
      meta += ",\"publish\":";
      append_ego(meta, message.ego_publish);
      meta += ",\"base_from_camera\":{\"valid\":";
      append_bool(meta, message.base_from_camera_valid);
      meta += ",\"t\":";
      append_vec3(meta, message.base_from_camera_t);
      meta += ",\"q\":";
      append_quat(meta, message.base_from_camera_q);
      meta += "}}";

      const CompensationPolicy & policy = message.policy;
      meta += ",\"comp_policy\":{\"solid_px\":";
      append_number(meta, policy.solid_px, 2);
      meta += ",\"warn_px\":";
      append_number(meta, policy.warn_px, 2);
      meta += ",\"hide_px\":";
      append_number(meta, policy.hide_px, 2);
      meta += ",\"pos_budget_m\":";
      append_number(meta, policy.pos_budget_m, 3);
      meta += ",\"localization_sigma_m\":";
      append_number(meta, policy.localization_sigma_m, 3);
      meta += ",\"uncertainty_model\":\"ticket05-fixture-prior-v1\",\"ttl_ms\":";
      append_number(meta, policy.ttl_ms, 1);
      meta += ",\"tau_decay_s\":";
      append_number(meta, policy.tau_decay_s, 3);
      meta += ",\"max_pred_age_s\":";
      append_number(meta, policy.max_pred_age_s, 3);
      meta += ",\"velocity_window_s\":";
      append_number(meta, message.velocity_window_s, 2);
      meta += "},\"degraded\":{\"flag\":";
      append_bool(meta, state.degraded);
      meta += ",\"masks_dropped\":" + std::to_string(state.masks_dropped);
      meta += ",\"objects_dropped\":" + std::to_string(state.objects_dropped);
      meta += ",\"depth_downsampled\":";
      append_bool(meta, state.depth_downsampled);
      meta += "},\"objects\":[";

      uint16_t object_count = 0;
      bool first = true;
      for (size_t i = 0; i < n_objects; ++i) {
        if (!state.include_object[i]) {
          continue;
        }
        const PerceptionObjectMessage & obj = message.objects[i];
        if (!first) {
          meta.push_back(',');
        }
        first = false;
        object_count++;
        meta += "{\"track_id\":" + std::to_string(obj.track_id);
        meta += ",\"class_id\":" + std::to_string(obj.class_id);
        meta += ",\"class_name\":";
        append_quoted(meta, obj.class_name);
        meta += ",\"confidence\":";
        append_number(meta, obj.confidence, 3);
        meta += ",\"state\":";
        append_quoted(meta, obj.state);
        meta += ",\"age_ms\":";
        append_number(meta, obj.age_ms, 1);
        meta += ",\"time_since_update_ms\":";
        append_number(meta, obj.time_since_update_ms, 1);
        meta += ",\"hits\":" + std::to_string(obj.hits);
        meta += ",\"box2d_capture\":[";
        append_number(meta, obj.box[0], 2);
        meta.push_back(',');
        append_number(meta, obj.box[1], 2);
        meta.push_back(',');
        append_number(meta, obj.box[2], 2);
        meta.push_back(',');
        append_number(meta, obj.box[3], 2);
        meta += "],\"mask\":";
        if (state.include_mask[i]) {
          meta += "{\"space\":";
          append_quoted(meta, obj.mask.space);
          meta += ",\"x0\":" + std::to_string(obj.mask.x0);
          meta += ",\"y0\":" + std::to_string(obj.mask.y0);
          meta += ",\"w\":" + std::to_string(obj.mask.w);
          meta += ",\"h\":" + std::to_string(obj.mask.h);
          meta += ",\"offset\":" + std::to_string(mask_offsets[i]);
          meta += ",\"length\":" + std::to_string(mask_lengths[i]);
          meta += "}";
        } else {
          meta += "null";
        }
        meta += ",\"mask_px\":" + std::to_string(obj.mask_px);
        meta += ",\"r_class_used\":";
        append_number(meta, obj.r_class_used, 3);
        meta += ",\"has_3d\":";
        append_bool(meta, obj.has_3d);
        meta += ",\"pos_sigma_m\":";
        append_number(meta, obj.pos_sigma_m, 3);
        meta += ",\"z_depth_m\":";
        append_number(meta, obj.z_depth_m, 4);
        meta += ",\"surface_method\":";
        append_quoted(meta, obj.surface_method);
        meta += ",\"cut\":{\"left\":";
        append_bool(meta, obj.cut.left);
        meta += ",\"right\":";
        append_bool(meta, obj.cut.right);
        meta += ",\"bottom\":";
        append_bool(meta, obj.cut.bottom);
        meta += ",\"mask_touch\":";
        append_bool(meta, obj.cut.mask_touch);
        meta += "},\"pos_cam_capture\":";
        append_vec3(meta, obj.pos_cam_capture);
        meta += ",\"pos_map_capture\":";
        append_vec3(meta, obj.pos_map_capture);
        meta += ",\"vel_world\":";
        append_vec3(meta, obj.vel_world, 4);
        meta += ",\"speed_mps\":";
        append_number(meta, obj.speed_mps, 4);
        meta += ",\"speed_kmh\":";
        append_number(meta, obj.speed_mps * 3.6, 3);
        meta += ",\"vel_state\":";
        append_quoted(meta, obj.vel_state);
        meta += ",\"vel_samples\":" + std::to_string(obj.vel_samples);
        meta += ",\"vel_coverage\":";
        append_number(meta, obj.vel_coverage, 4);
        meta += ",\"vel_age_ms\":";
        append_number(meta, obj.vel_age_ms, 1);
        meta += ",\"vel_sigma_mps\":";
        append_number(meta, obj.vel_sigma_mps, 4);
        meta += ",\"vel_window_s\":";
        append_number(meta, obj.vel_window_s, 2);
        meta += ",\"vel_last_update_ts_us\":" + std::to_string(
          static_cast<uint64_t>(std::max(0.0, obj.vel_last_update_ts_s) * 1e6));
        meta += ",\"moving\":";
        append_bool(meta, obj.moving);
        meta += ",\"moving_threshold_mps\":";
        append_number(meta, obj.moving_threshold_mps, 3);
        meta += ",\"v_max_prior_mps\":";
        append_number(meta, obj.v_max_prior_mps, 2);
        meta += ",\"a_max_prior_mps2\":";
        append_number(meta, obj.a_max_prior_mps2, 2);
        meta += ",\"comp_mode\":";
        append_quoted(meta, obj.comp_mode);
        meta += ",\"align_target_ts_us\":" + std::to_string(
          static_cast<uint64_t>(std::max(0.0, obj.align_target_ts_s) * 1e6));
        meta += ",\"decay_factor\":";
        append_number(meta, obj.decay_factor, 4);
        meta += ",\"pred_pos_map\":";
        append_vec3(meta, obj.pred_pos_map);
        meta += ",\"pred_pos_base_link\":";
        append_vec3(meta, obj.pred_pos_base_link);
        meta += ",\"pred_pixel\":[";
        append_number(meta, obj.pred_pixel[0], 2);
        meta.push_back(',');
        append_number(meta, obj.pred_pixel[1], 2);
        meta += "],\"pred_residual_sigma_m\":";
        append_number(meta, obj.pred_residual_sigma_m, 5);
        meta += ",\"pred_residual_px\":";
        append_number(meta, obj.pred_residual_px, 2);
        meta += ",\"pred_budget_ok\":";
        append_bool(meta, obj.pred_budget_ok);
        meta += ",\"predict_valid_until_ts_us\":" + std::to_string(
          static_cast<uint64_t>(
            std::max(0.0, obj.predict_valid_until_ts_s) * 1e6));
        meta += ",\"gate\":";
        append_quoted(meta, obj.gate);
        meta += ",\"out_of_fov\":";
        append_bool(meta, obj.out_of_fov);
        meta += ",\"occluded\":";
        append_bool(meta, obj.occluded);
        meta += ",\"live_draw\":";
        append_bool(meta, obj.live_draw);
        meta += ",\"omit_reason\":";
        append_quoted(meta, obj.omit_reason);
        meta += "}";
      }
      meta += "]}";

      std::vector<uint8_t> depth_bytes;
      depth_bytes.reserve(state.depth.size() * 2);
      if (state.depth_present) {
        for (uint16_t v : state.depth) {
          put_u16(depth_bytes, v);
        }
      }

      PerceptionHeader header;
      header.frame_id = message.frame_id;
      header.capture_ts_us = ts_us(message.capture_ts_ns);
      header.fusion_ts_us = ts_us(message.fusion_ts_ns);
      header.publish_ts_us = ts_us(message.publish_ts_ns);
      header.metadata_bytes = static_cast<uint32_t>(meta.size());
      header.depth_bytes = static_cast<uint32_t>(depth_bytes.size());
      header.depth_width = state.depth_present ? static_cast<uint16_t>(state.depth_w) : 0;
      header.depth_height = state.depth_present ? static_cast<uint16_t>(state.depth_h) : 0;
      header.object_count = object_count;
      header.mask_count = mask_count;
      header.mask_bytes = static_cast<uint32_t>(mask_blob.size());
      header.payload_bytes = static_cast<uint32_t>(
        kPerceptionHeaderBytes + meta.size() + depth_bytes.size() + mask_blob.size());
      header.flags = 0;
      if (message.depth_valid && state.depth_present) {
        header.flags |= kPerceptionFlagDepthValid;
      }
      if (message.seg_valid) {
        header.flags |= kPerceptionFlagSegValid;
      }
      if (message.plane.valid) {
        header.flags |= kPerceptionFlagPlaneValid;
      }
      if (message.ego_capture.valid) {
        header.flags |= kPerceptionFlagCapturePoseValid;
      }
      if (message.ego_publish.valid) {
        header.flags |= kPerceptionFlagPublishPoseValid;
      }
      if (message.k.valid && message.k.intrinsics.valid) {
        header.flags |= kPerceptionFlagKValid;
      }
      if (message.eis.valid) {
        header.flags |= kPerceptionFlagEisValid;
      }
      if (state.degraded) {
        header.flags |= kPerceptionFlagDegraded;
      }
      if (state.depth_downsampled) {
        header.flags |= kPerceptionFlagDepthDownsampled;
      }
      if (state.masks_dropped > 0) {
        header.flags |= kPerceptionFlagMasksDropped;
      }
      if (state.objects_dropped > 0) {
        header.flags |= kPerceptionFlagObjectsDropped;
      }

      std::vector<uint8_t> bytes;
      bytes.reserve(4 + header.payload_bytes);
      put_u32(bytes, header.payload_bytes);
      put_u32(bytes, header.magic);
      put_u16(bytes, header.schema_version);
      put_u16(bytes, header.flags);
      put_u64(bytes, header.frame_id);
      put_u64(bytes, header.capture_ts_us);
      put_u64(bytes, header.fusion_ts_us);
      put_u64(bytes, header.publish_ts_us);
      put_u32(bytes, header.metadata_bytes);
      put_u32(bytes, header.depth_bytes);
      put_u16(bytes, header.depth_width);
      put_u16(bytes, header.depth_height);
      put_u16(bytes, header.object_count);
      put_u16(bytes, header.mask_count);
      put_u32(bytes, header.mask_bytes);
      put_u32(bytes, header.payload_bytes);
      bytes.insert(bytes.end(), meta.begin(), meta.end());
      bytes.insert(bytes.end(), depth_bytes.begin(), depth_bytes.end());
      bytes.insert(bytes.end(), mask_blob.begin(), mask_blob.end());
      return bytes;
    };

  auto mark_degraded = [&]() {
      state.degraded = true;
    };
  std::vector<uint8_t> bytes = build_bytes();
  while (bytes.size() > limits.max_bytes) {
    // 1. Drop the mask of the lowest-confidence included object.
    int mask_choice = -1;
    for (size_t i = 0; i < n_objects; ++i) {
      if (!state.include_object[i] || !state.include_mask[i]) {
        continue;
      }
      if (mask_choice < 0 ||
        message.objects[i].confidence < message.objects[mask_choice].confidence)
      {
        mask_choice = static_cast<int>(i);
      }
    }
    if (mask_choice >= 0) {
      state.include_mask[mask_choice] = false;
      state.masks_dropped++;
      mark_degraded();
      bytes = build_bytes();
      continue;
    }
    // 2. Downsample the depth grid by two until it fits or reaches the floor.
    if (state.depth_present &&
      (state.depth_w > static_cast<int>(limits.min_depth_width) ||
      state.depth_h > static_cast<int>(limits.min_depth_height)) &&
      state.depth_w > 1 && state.depth_h > 1)
    {
      int nw = 0;
      int nh = 0;
      std::vector<uint16_t> half = halve_depth(
        state.depth, state.depth_w, state.depth_h, nw, nh);
      if (nw < static_cast<int>(limits.min_depth_width) ||
        nh < static_cast<int>(limits.min_depth_height))
      {
        // Clamp at the configured floor instead of dropping below it.
        nw = std::max(nw, std::min(state.depth_w, static_cast<int>(limits.min_depth_width)));
        nh = std::max(nh, std::min(state.depth_h, static_cast<int>(limits.min_depth_height)));
        half = resample_depth(state.depth, state.depth_w, state.depth_h, nw, nh);
      }
      state.depth = std::move(half);
      state.depth_w = nw;
      state.depth_h = nh;
      state.depth_downsampled = true;
      mark_degraded();
      bytes = build_bytes();
      continue;
    }
    // 3. Drop the lowest-confidence included object.
    int obj_choice = -1;
    for (size_t i = 0; i < n_objects; ++i) {
      if (!state.include_object[i]) {
        continue;
      }
      if (obj_choice < 0 ||
        message.objects[i].confidence < message.objects[obj_choice].confidence)
      {
        obj_choice = static_cast<int>(i);
      }
    }
    if (obj_choice >= 0) {
      state.include_object[obj_choice] = false;
      state.objects_dropped++;
      mark_degraded();
      bytes = build_bytes();
      continue;
    }
    break;
  }
  if (bytes.size() > limits.max_bytes) {
    result.error = "perception message exceeds max_bytes even after degradation";
    return;
  }
  result.ok = true;
  result.bytes = std::move(bytes);
  result.degraded = state.degraded;
  result.masks_dropped = state.masks_dropped > 0;
  result.objects_dropped = state.objects_dropped > 0;
  result.depth_downsampled = state.depth_downsampled;
  result.masks_dropped_count = state.masks_dropped;
  result.objects_dropped_count = state.objects_dropped;
  result.depth_width = state.depth_present ? static_cast<uint16_t>(state.depth_w) : 0;
  result.depth_height = state.depth_present ? static_cast<uint16_t>(state.depth_h) : 0;
  PerceptionHeader parsed;
  size_t payload_offset = 0;
  if (parse_perception_header(result.bytes.data(), result.bytes.size(), parsed, payload_offset)) {
    result.object_count = parsed.object_count;
    result.mask_count = parsed.mask_count;
    result.payload_bytes = parsed.payload_bytes;
  }
}  // NOLINT(readability/fn_size)

bool parse_perception_header(
  const uint8_t * data, size_t size, PerceptionHeader & header, size_t & payload_offset)
{
  payload_offset = 0;
  if (!data || size < 4 + kPerceptionHeaderBytes) {
    return false;
  }
  const uint32_t payload_len = get_u32(data);
  if (payload_len < kPerceptionHeaderBytes || 4 + static_cast<size_t>(payload_len) > size) {
    return false;
  }
  const uint8_t * p = data + 4;
  header.magic = get_u32(p);
  if (header.magic != kPerceptionMagic) {
    return false;
  }
  header.schema_version = get_u16(p + 4);
  if (header.schema_version != kPerceptionSchemaVersion) {
    return false;
  }
  header.flags = get_u16(p + 6);
  header.frame_id = get_u64(p + 8);
  header.capture_ts_us = get_u64(p + 16);
  header.fusion_ts_us = get_u64(p + 24);
  header.publish_ts_us = get_u64(p + 32);
  header.metadata_bytes = get_u32(p + 40);
  header.depth_bytes = get_u32(p + 44);
  header.depth_width = get_u16(p + 48);
  header.depth_height = get_u16(p + 50);
  header.object_count = get_u16(p + 52);
  header.mask_count = get_u16(p + 54);
  header.mask_bytes = get_u32(p + 56);
  header.payload_bytes = get_u32(p + 60);
  if (header.payload_bytes != payload_len) {
    return false;
  }
  if (static_cast<uint64_t>(kPerceptionHeaderBytes) + header.metadata_bytes +
    header.depth_bytes + header.mask_bytes != header.payload_bytes)
  {
    return false;
  }
  if (header.depth_width > 192 || header.depth_height > 108) {
    return false;
  }
  if (static_cast<size_t>(header.depth_width) * header.depth_height * 2 !=
    header.depth_bytes)
  {
    return false;
  }
  if (payload_len > 65536) {
    return false;
  }
  payload_offset = 4 + kPerceptionHeaderBytes;
  return true;
}
}  // namespace robot_webrtc::av
