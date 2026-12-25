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
#include "robot_webrtc/av/webrtc/av_control_protocol.hpp"

#include <cmath>
#include <cstdint>
#include <iomanip>
#include <limits>
#include <sstream>
#include <string>

#include "robot_webrtc/common/json/json_object.hpp"

namespace robot_webrtc::av
{
namespace
{
using common::JsonBuilder;
using common::JsonObject;
using common::JsonValue;

bool read_integer_field(
  const JsonObject & object, const char * key, bool & has, int & value,
  std::string & error)
{
  JsonValue field;
  if (!object.get(key, field)) {
    return true;
  }
  if (!field.is_number() || !std::isfinite(field.number) ||
    std::floor(field.number) != field.number ||
    field.number < static_cast<double>(std::numeric_limits<int>::min()) ||
    field.number > static_cast<double>(std::numeric_limits<int>::max()))
  {
    error = std::string(key) + " must be an integer";
    return false;
  }
  has = true;
  value = static_cast<int>(field.number);
  return true;
}

bool read_bool_field(
  const JsonObject & object, const char * key, bool & has, bool & value,
  std::string & error)
{
  JsonValue field;
  if (!object.get(key, field)) {
    return true;
  }
  if (!field.is_bool()) {
    error = std::string(key) + " must be a boolean";
    return false;
  }
  has = true;
  value = field.boolean;
  return true;
}

std::string audio_media_json(const AudioMediaState & state)
{
  JsonBuilder builder;
  builder.boolean("enabled", state.enabled);
  builder.boolean("available", state.available);
  builder.boolean("degraded", state.degraded);
  builder.boolean("aec_available", state.aec_available);
  builder.boolean("ptt_mode", state.ptt_mode);
  builder.boolean("ptt_active", state.ptt_active);
  builder.boolean("mic_muted", state.mic_muted);
  builder.boolean("speaker_muted", state.speaker_muted);
  builder.number("volume", state.volume);
  builder.string("device", state.device);
  builder.boolean("fallback_active", state.fallback_active);
  builder.integer("periods_processed", static_cast<int64_t>(state.periods_processed));
  builder.integer("capture_xruns", static_cast<int64_t>(state.capture_xruns));
  builder.integer("playback_xruns", static_cast<int64_t>(state.playback_xruns));
  builder.integer("recoveries", static_cast<int64_t>(state.recoveries));
  builder.integer("recover_failures", static_cast<int64_t>(state.recover_failures));
  builder.integer("reopens", static_cast<int64_t>(state.reopens));
  builder.integer("encoded_packets", static_cast<int64_t>(state.encoded_packets));
  builder.integer("encoded_bytes", static_cast<int64_t>(state.encoded_bytes));
  builder.integer("decoded_packets", static_cast<int64_t>(state.decoded_packets));
  builder.integer("remote_dropped", static_cast<int64_t>(state.remote_dropped));
  builder.integer("mic_muted_blocks", static_cast<int64_t>(state.mic_muted_blocks));
  return builder.str();
}

std::string format_number(double value)
{
  if (!std::isfinite(value)) {
    return "0";
  }
  std::ostringstream out;
  out << std::setprecision(9) << value;
  return out.str();
}

template<typename T>
std::string matrix_json(const T * values, size_t count)
{
  std::string out = "[";
  for (size_t i = 0; i < count; ++i) {
    if (i != 0) {
      out += ",";
    }
    out += format_number(values[i]);
  }
  out += "]";
  return out;
}

std::string crop_json(const CropRect & crop)
{
  return "[" + std::to_string(crop.x) + "," + std::to_string(crop.y) + "," +
         std::to_string(crop.width) + "," + std::to_string(crop.height) + "]";
}

std::string pose_json(const PoseStamped & pose)
{
  if (!pose.valid) {
    return "{\"valid\":false}";
  }
  JsonBuilder builder;
  builder.boolean("valid", true);
  builder.string("target_frame", pose.target_frame);
  builder.string("source_frame", pose.source_frame);
  builder.integer("stamp_ns", pose.stamp_ns);
  builder.raw("translation", matrix_json(pose.translation, 3));
  builder.raw("rotation", matrix_json(pose.rotation, 4));
  return builder.str();
}
}  // namespace

bool parse_av_control_command(
  const std::string & payload, AvControlCommand & out, std::string & error)
{
  error.clear();
  out = AvControlCommand{};
  JsonObject object;
  if (!object.parse(payload.data(), payload.size(), error)) {
    if (error.empty()) {
      error = "malformed json";
    }
    return false;
  }
  JsonValue type_value;
  if (!object.get("type", type_value) || !type_value.is_string()) {
    error = "missing type";
    return false;
  }
  out.raw_type = type_value.text;
  if (out.raw_type == "keyframe_request") {
    out.type = AvControlCommandType::kKeyframeRequest;
    return true;
  }
  if (out.raw_type == "e2e_report") {
    out.type = AvControlCommandType::kE2eReport;
    return true;
  }
  if (out.raw_type == "media_config") {
    out.type = AvControlCommandType::kMediaConfig;
    AvMediaConfigRequest & request = out.media_config;
    if (!read_integer_field(object, "width", request.has_width, request.width, error) ||
      !read_integer_field(object, "height", request.has_height, request.height, error) ||
      !read_integer_field(object, "fps", request.has_fps, request.fps, error))
    {
      return false;
    }
    // Canonical field from the benchmark protocol is `bitrate`; accept
    // `bitrate_bps` as an alias when the browser uses the explicit name.
    JsonValue bitrate;
    if (object.get("bitrate", bitrate)) {
      if (!read_integer_field(
          object, "bitrate", request.has_bitrate, request.bitrate_bps, error))
      {
        return false;
      }
    } else if (object.get("bitrate_bps", bitrate)) {
      if (!read_integer_field(
          object, "bitrate_bps", request.has_bitrate, request.bitrate_bps, error))
      {
        return false;
      }
    }
    return true;
  }
  if (out.raw_type == "audio_control") {
    out.type = AvControlCommandType::kAudioControl;
    AudioControlRequest & request = out.audio_control;
    JsonValue field;
    if (object.get("ptt_active", field)) {
      if (!field.is_bool()) {
        error = "ptt_active must be a boolean";
        return false;
      }
      request.has_ptt_active = true;
      request.ptt_active = field.boolean;
    } else if (object.get("ptt", field)) {
      if (!field.is_bool()) {
        error = "ptt must be a boolean";
        return false;
      }
      request.has_ptt_active = true;
      request.ptt_active = field.boolean;
    }
    if (!read_bool_field(
        object, "ptt_mode", request.has_ptt_mode, request.ptt_mode, error) ||
      !read_bool_field(
        object, "mic_muted", request.has_mic_muted, request.mic_muted, error) ||
      !read_bool_field(
        object, "speaker_muted", request.has_speaker_muted,
        request.speaker_muted, error))
    {
      return false;
    }
    if (object.get("volume", field)) {
      if (!field.is_number() || !std::isfinite(field.number)) {
        error = "volume must be a number";
        return false;
      }
      request.has_volume = true;
      request.volume = field.number;
    }
    if (!request.has_ptt_active && !request.has_ptt_mode &&
      !request.has_mic_muted && !request.has_speaker_muted &&
      !request.has_volume)
    {
      error = "audio_control requires at least one field";
      return false;
    }
    return true;
  }
  out.type = AvControlCommandType::kUnknown;
  return true;
}

bool resolve_media_config(
  const AvMediaConfigRequest & request, const AvMediaConfig & current,
  AvMediaConfig & out, std::string & error)
{
  error.clear();
  out = current;
  if (request.has_width != request.has_height) {
    error = "width and height must be set together";
    return false;
  }
  if (request.has_width && request.has_height) {
    if (request.width < 16 || request.height < 16 ||
      request.width > 4096 || request.height > 4096)
    {
      error = "width/height out of range";
      return false;
    }
    if ((request.width % 2) != 0 || (request.height % 2) != 0) {
      error = "width/height must be even";
      return false;
    }
    out.width = request.width;
    out.height = request.height;
  }
  if (request.has_fps) {
    if (request.fps < 1 || request.fps > 60) {
      error = "fps out of range";
      return false;
    }
    out.fps = request.fps;
  }
  if (request.has_bitrate) {
    if (request.bitrate_bps < 100'000 || request.bitrate_bps > 100'000'000) {
      error = "bitrate out of range";
      return false;
    }
    out.bitrate_bps = request.bitrate_bps;
  }
  if (out.fps < 1 || out.fps > 60) {
    error = "fps out of range";
    return false;
  }
  if (out.bitrate_bps < 100'000 || out.bitrate_bps > 100'000'000) {
    error = "bitrate out of range";
    return false;
  }
  if ((out.width == 0) != (out.height == 0)) {
    error = "width and height must both be zero or both set";
    return false;
  }
  return true;
}

std::string frame_meta_json(const FrameMetaRecord & record)
{
  JsonBuilder builder;
  builder.string("type", "frame_meta");
  builder.integer("frame_id", static_cast<int64_t>(record.frame_id));
  builder.integer("sequence", static_cast<int64_t>(record.sequence));
  builder.integer("rtp_timestamp", static_cast<int64_t>(record.rtp_timestamp));
  builder.integer("capture_ts_mono_ns", record.capture_ts_mono_ns);
  builder.integer("ros_stamp_ns", record.ros_stamp_ns);
  builder.integer("encode_done_ts_mono_ns", record.encode_done_ts_mono_ns);
  builder.integer("width", record.width);
  builder.integer("height", record.height);
  builder.boolean("keyframe", record.keyframe);
  builder.string("camera_model", record.camera_model);
  builder.string("ros_frame_id", record.ros_frame_id);
  builder.string("calibration_version", record.calibration_version);
  builder.string("k_stab_version", record.k_stab_version);
  JsonBuilder eis;
  eis.boolean("valid", record.eis_valid);
  eis.raw("k_stab", matrix_json(record.k_stab, 9));
  eis.raw("virtual_rotation", matrix_json(record.virtual_rotation, 9));
  eis.raw("source_crop", crop_json(record.source_crop));
  eis.integer("lookahead_frames", record.lookahead_frames);
  eis.integer("warp_rows", record.warp_rows);
  builder.raw("eis", eis.str());
  JsonBuilder pose;
  pose.boolean("valid", record.map_from_base.valid || record.base_from_camera.valid);
  pose.raw("map_from_base", pose_json(record.map_from_base));
  pose.raw("base_from_camera", pose_json(record.base_from_camera));
  builder.raw("pose", pose.str());
  return builder.str();
}

std::string media_state_json(const AvMediaState & state)
{
  JsonBuilder builder;
  builder.string("type", "media_state");
  builder.string("encoder", state.encoder);
  builder.integer("width", state.width);
  builder.integer("height", state.height);
  builder.integer("fps", state.fps);
  builder.integer("bitrate_bps", state.bitrate_bps);
  builder.integer("gop_frames", state.gop_frames);
  builder.integer("viewers", static_cast<int64_t>(state.viewers));
  builder.integer("max_viewers", static_cast<int64_t>(state.max_viewers));
  builder.boolean("encoding", state.encoding);
  builder.raw("audio", audio_media_json(state.audio));
  return builder.str();
}

std::string media_config_ack_json(
  bool ok, const AvMediaState & state, const std::string & error)
{
  JsonBuilder builder;
  builder.string("type", "media_config_ack");
  builder.boolean("ok", ok);
  builder.integer("width", state.width);
  builder.integer("height", state.height);
  builder.integer("fps", state.fps);
  builder.integer("bitrate_bps", state.bitrate_bps);
  if (!error.empty()) {
    builder.string("error", error);
  }
  return builder.str();
}

std::string audio_control_ack_json(
  bool ok, const AudioMediaState & state, const std::string & error)
{
  JsonBuilder builder;
  builder.string("type", "audio_control_ack");
  builder.boolean("ok", ok);
  builder.raw("audio", audio_media_json(state));
  if (!error.empty()) {
    builder.string("error", error);
  }
  return builder.str();
}

std::string keyframe_ack_json(bool ok, const std::string & reason)
{
  JsonBuilder builder;
  builder.string("type", "keyframe_ack");
  builder.boolean("ok", ok);
  if (!reason.empty()) {
    builder.string("reason", reason);
  }
  return builder.str();
}

std::string control_error_json(const std::string & error, const std::string & message)
{
  JsonBuilder builder;
  builder.string("type", "control_error");
  builder.string("error", error);
  if (!message.empty()) {
    builder.string("message", message);
  }
  return builder.str();
}
}  // namespace robot_webrtc::av
