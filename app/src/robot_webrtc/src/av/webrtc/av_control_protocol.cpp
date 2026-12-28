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
#include <cstdio>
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
using common::JsonArray;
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

bool read_number_field(
  const JsonObject & object, const char * key, bool & has, double & value,
  std::string & error)
{
  JsonValue field;
  if (!object.get(key, field)) {
    return true;
  }
  if (!field.is_number() || !std::isfinite(field.number)) {
    error = std::string(key) + " must be a number";
    return false;
  }
  has = true;
  value = field.number;
  return true;
}

bool read_u64_field(
  const JsonObject & object, const char * key, uint64_t & value,
  std::string & error)
{
  JsonValue field;
  if (!object.get(key, field)) {
    return true;
  }
  if (!field.is_number() || !std::isfinite(field.number) ||
    field.number < 0.0 ||
    field.number > 9.0e15 || std::floor(field.number) != field.number)
  {
    error = std::string(key) + " must be a non-negative integer";
    return false;
  }
  value = static_cast<uint64_t>(field.number);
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
    AvE2eReport & report = out.e2e;
    JsonValue field;
    if (object.get("timestamp", field)) {
      if (!field.is_string()) {
        error = "timestamp must be a string";
        return false;
      }
      report.has_timestamp = true;
      report.timestamp = field.text;
    }
    auto read_double = [&](const char * key, double & target) -> bool {
        bool has = false;
        double value = 0.0;
        if (!read_number_field(object, key, has, value, error)) {
          return false;
        }
        if (has) {
          target = value;
        }
        return true;
      };
    if (!read_double("jitterBuffer", report.jitter_buffer_ms) ||
      !read_double("decode", report.decode_ms) ||
      !read_double("videoBuffer", report.video_buffer_ms) ||
      !read_double("totalPlayback", report.total_playback_ms) ||
      !read_double("rtt", report.rtt_ms) ||
      !read_double("packetLoss", report.packet_loss) ||
      !read_double("fps", report.fps) ||
      !read_u64_field(object, "framesDecoded", report.frames_decoded, error) ||
      !read_u64_field(object, "framesDropped", report.frames_dropped, error) ||
      !read_u64_field(object, "reportCount", report.report_count, error))
    {
      return false;
    }
    if (object.get("clockOffset", field)) {
      if (!field.is_number() || !std::isfinite(field.number)) {
        error = "clockOffset must be a number";
        return false;
      }
      report.has_clock_offset = true;
      report.clock_offset_ms = field.number;
    }
    if (object.get("clockOffsetUncertainty", field)) {
      if (!field.is_number() || !std::isfinite(field.number) ||
        field.number < 0.0)
      {
        error = "clockOffsetUncertainty must be a non-negative number";
        return false;
      }
      report.has_clock_uncertainty = true;
      report.clock_offset_uncertainty_ms = field.number;
    }
    if (!read_u64_field(
        object, "clockOffsetSamples", report.clock_offset_samples, error))
    {
      return false;
    }
    if (object.get("e2eMs", field)) {
      if (!field.is_number() || !std::isfinite(field.number)) {
        error = "e2eMs must be a finite number";
        return false;
      }
      report.has_e2e_ms = true;
      report.e2e_ms = field.number;
    }
    if (object.get("e2eSamples", field)) {
      if (!field.is_array()) {
        error = "e2eSamples must be an array";
        return false;
      }
      JsonArray samples;
      if (!field.as_array(samples)) {
        error = "e2eSamples must be an array";
        return false;
      }
      if (samples.overflowed()) {
        error = "e2eSamples must contain at most 64 samples";
        return false;
      }
      for (size_t i = 0; i < samples.count(); ++i) {
        JsonValue item;
        if (!samples.at(i, item) || !item.is_number() ||
          !std::isfinite(item.number))
        {
          error = "e2eSamples must contain finite numbers";
          return false;
        }
        report.e2e_samples_ms.push_back(item.number);
      }
    }
    if (object.get("audio", field)) {
      if (!field.is_object()) {
        error = "audio must be an object";
        return false;
      }
      JsonObject audio;
      std::string nested_error;
      if (!audio.parse(field.text.data(), field.text.size(), nested_error)) {
        error = "audio: " + nested_error;
        return false;
      }
      auto read_audio_double = [&](const char * key, double & target) -> bool {
          bool has = false;
          double value = 0.0;
          if (!read_number_field(audio, key, has, value, error)) {
            return false;
          }
          if (has) {
            target = value;
          }
          return true;
        };
      AvAudioE2eReport & audio_report = report.audio;
      if (!read_audio_double("e2e", audio_report.e2e_ms) ||
        !read_audio_double("jitterBuffer", audio_report.jitter_buffer_ms) ||
        !read_audio_double("decode", audio_report.decode_ms) ||
        !read_audio_double("playout", audio_report.playout_ms) ||
        !read_audio_double("fps", audio_report.fps) ||
        !read_u64_field(audio, "packetsReceived", audio_report.packets_received, error) ||
        !read_u64_field(audio, "packetsLost", audio_report.packets_lost, error))
      {
        return false;
      }
      audio_report.valid = true;
    }
    return true;
  }
  if (out.raw_type == "ping") {
    out.type = AvControlCommandType::kPing;
    JsonValue t0;
    if (!object.get("t0", t0) || !t0.is_number() ||
      !std::isfinite(t0.number))
    {
      error = "ping requires a numeric t0";
      return false;
    }
    out.ping_t0_ms = t0.number;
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
  builder.integer("quality_level", state.quality_level);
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

std::string pong_json(double t0_ms, double t1_ms)
{
  JsonBuilder builder;
  builder.string("type", "pong");
  builder.number("t0", t0_ms);
  builder.number("t1", t1_ms);
  return builder.str();
}

std::string quality_level_json(
  int level, const AdaptiveVideoParams & params, const std::string & reason)
{
  JsonBuilder builder;
  builder.string("type", "quality_level");
  builder.integer("level", level);
  builder.integer("width", params.width);
  builder.integer("height", params.height);
  builder.integer("fps", params.fps);
  builder.integer("bitrate_bps", params.bitrate_bps);
  if (!reason.empty()) {
    builder.string("reason", reason);
  }
  return builder.str();
}

namespace
{
std::string stage_summary_json(const StageLatencySummary & summary)
{
  JsonBuilder builder;
  builder.integer("count", static_cast<int64_t>(summary.count));
  builder.number("last_ms", summary.last_ms);
  builder.number("mean_ms", summary.mean_ms);
  builder.number("p50_ms", summary.p50_ms);
  builder.number("p95_ms", summary.p95_ms);
  builder.number("p99_ms", summary.p99_ms);
  return builder.str();
}

std::string ai_stage_summary_json(const StageLatencySummary & summary)
{
  JsonBuilder builder;
  builder.integer("count", static_cast<int64_t>(summary.count));
  builder.number("p50_ms", summary.p50_ms);
  builder.number("p95_ms", summary.p95_ms);
  builder.number("p99_ms", summary.p99_ms);
  return builder.str();
}

std::string rtp_counters_json(const RtpCounters & counters)
{
  JsonBuilder builder;
  builder.integer(
    "packets_sent", static_cast<int64_t>(counters.packets_sent));
  builder.integer("bytes_sent", static_cast<int64_t>(counters.bytes_sent));
  builder.integer(
    "packets_received", static_cast<int64_t>(counters.packets_received));
  builder.integer(
    "bytes_received", static_cast<int64_t>(counters.bytes_received));
  return builder.str();
}

std::string rtcp_counters_json(const RtcpCounters & counters)
{
  JsonBuilder builder;
  builder.integer(
    "packets_sent", static_cast<int64_t>(counters.packets_sent));
  builder.integer(
    "packets_received", static_cast<int64_t>(counters.packets_received));
  builder.integer("sr_sent", static_cast<int64_t>(counters.sr_sent));
  builder.integer("sr_received", static_cast<int64_t>(counters.sr_received));
  builder.integer("rr_sent", static_cast<int64_t>(counters.rr_sent));
  builder.integer("rr_received", static_cast<int64_t>(counters.rr_received));
  builder.integer("nack_received", static_cast<int64_t>(counters.nack_received));
  builder.integer("pli_received", static_cast<int64_t>(counters.pli_received));
  builder.integer("fir_received", static_cast<int64_t>(counters.fir_received));
  builder.integer("remb_received", static_cast<int64_t>(counters.remb_received));
  builder.boolean("report_valid", counters.report_valid);
  builder.number("fraction_lost", counters.last_fraction_lost);
  builder.integer(
    "packets_lost", static_cast<int64_t>(counters.last_packets_lost));
  builder.number("jitter_ms", counters.last_jitter_ms);
  return builder.str();
}

std::string ai_branch_json(const AiBranchMetrics & ai)
{
  JsonBuilder builder;
  builder.boolean("available", ai.available);
  builder.integer("frames", static_cast<int64_t>(ai.frames));
  builder.integer(
    "frames_dropped_ttl", static_cast<int64_t>(ai.frames_dropped_ttl));
  JsonBuilder stages;
  stages.raw("dispatch_wait", ai_stage_summary_json(ai.dispatch_wait));
  stages.raw("seg_prepare", ai_stage_summary_json(ai.seg_prepare));
  stages.raw("seg", ai_stage_summary_json(ai.seg));
  stages.raw("depth_prepare", ai_stage_summary_json(ai.depth_prepare));
  stages.raw("depth", ai_stage_summary_json(ai.depth));
  stages.raw("join_wait", ai_stage_summary_json(ai.join_wait));
  stages.raw("postprocess", ai_stage_summary_json(ai.postprocess));
  stages.raw("tracking", ai_stage_summary_json(ai.tracking));
  stages.raw("fusion", ai_stage_summary_json(ai.fusion));
  stages.raw("compensation", ai_stage_summary_json(ai.compensation));
  stages.raw("publish", ai_stage_summary_json(ai.publish));
  stages.raw("total", ai_stage_summary_json(ai.total));
  builder.raw("stages_ms", stages.str());
  return builder.str();
}

std::string browser_e2e_json(const BrowserE2eMetrics & e2e)
{
  JsonBuilder builder;
  builder.boolean("valid", e2e.valid);
  if (e2e.valid) {
    builder.string("session_id", e2e.session_id);
    builder.integer("report_count", static_cast<int64_t>(e2e.report_count));
    builder.integer("age_ms", e2e.age_ms);
    builder.number("jitter_buffer_ms", e2e.jitter_buffer_ms);
    builder.number("decode_ms", e2e.decode_ms);
    builder.number("video_buffer_ms", e2e.video_buffer_ms);
    builder.number("total_playback_ms", e2e.total_playback_ms);
    builder.number("rtt_ms", e2e.rtt_ms);
    builder.number("packet_loss", e2e.packet_loss);
    builder.number("packet_loss_percent", e2e.packet_loss * 100.0);
    builder.number("fps", e2e.fps);
    builder.integer(
      "frames_decoded", static_cast<int64_t>(e2e.frames_decoded));
    builder.integer(
      "frames_dropped", static_cast<int64_t>(e2e.frames_dropped));
    builder.integer(
      "frame_drop_delta", static_cast<int64_t>(e2e.frame_drop_delta));
    builder.raw("e2e_ms", stage_summary_json(e2e.e2e));
  }
  return builder.str();
}

std::string browser_audio_e2e_json(const BrowserAudioE2eMetrics & audio)
{
  JsonBuilder builder;
  builder.boolean("valid", audio.valid);
  if (audio.valid) {
    builder.number("e2e_ms", audio.e2e_ms);
    builder.number("jitter_buffer_ms", audio.jitter_buffer_ms);
    builder.number("decode_ms", audio.decode_ms);
    builder.number("playout_ms", audio.playout_ms);
    builder.number("fps", audio.fps);
    builder.integer(
      "packets_received", static_cast<int64_t>(audio.packets_received));
    builder.integer(
      "packets_lost", static_cast<int64_t>(audio.packets_lost));
  }
  return builder.str();
}

std::string clock_offset_json(const ClockOffsetMetrics & clock)
{
  JsonBuilder builder;
  builder.boolean("valid", clock.valid);
  if (clock.valid) {
    builder.number("offset_ms", clock.offset_ms);
    builder.number("uncertainty_ms", clock.uncertainty_ms);
    builder.integer("samples", static_cast<int64_t>(clock.samples));
    builder.integer("age_ms", clock.age_ms);
  }
  return builder.str();
}

std::string compact_ms_or_null(int64_t ns)
{
  if (ns <= 0) {
    return "null";
  }
  char buffer[48];
  std::snprintf(buffer, sizeof(buffer), "%.2f", static_cast<double>(ns) / 1e6);
  std::string text(buffer);
  while (!text.empty() && text.back() == '0') {
    text.pop_back();
  }
  if (!text.empty() && text.back() == '.') {
    text.pop_back();
  }
  return text.empty() ? "0" : text;
}

// The frame table is the largest part of the 1 Hz media_stats message; keep
// it compact (short keys, milliseconds, 0.01 ms resolution) so the whole
// message stays below the 8 KB ticket-14 budget even with 30 frames.
// Keys: id=frame_id, rtp=rtp_ts, cap=capture_mono, eis=eis_done,
// e0=encode_start, e1=encode_done, s0=send_mono, s1=send_done.  Timestamps are
// robot CLOCK_MONOTONIC milliseconds.  keyframe/bytes stay on frame_meta so
// the 1 Hz frame table fits the 8 KB budget with realistic monotonic clocks.
std::string frame_table_json(const std::vector<VideoFrameDetail> & frames)
{
  std::string out = "[";
  for (size_t i = 0; i < frames.size(); ++i) {
    const VideoFrameDetail & frame = frames[i];
    if (i != 0) {
      out += ",";
    }
    out += "{\"id\":" + std::to_string(frame.frame_id);
    out += ",\"rtp\":" + std::to_string(frame.rtp_timestamp);
    out += ",\"cap\":" + compact_ms_or_null(frame.capture_ts_mono_ns);
    out += ",\"eis\":" + compact_ms_or_null(frame.eis_done_ts_mono_ns);
    out += ",\"e0\":" + compact_ms_or_null(frame.encode_submit_ts_mono_ns);
    out += ",\"e1\":" + compact_ms_or_null(frame.encode_done_ts_mono_ns);
    out += ",\"s0\":" + compact_ms_or_null(frame.send_ts_mono_ns);
    out += ",\"s1\":" + compact_ms_or_null(frame.send_done_ts_mono_ns);
    out += "}";
  }
  out += "]";
  return out;
}
}  // namespace

std::string media_stats_json(
  const MediaStatsSnapshot & snapshot, uint64_t sequence)
{
  JsonBuilder builder;
  builder.string("type", "media_stats");
  builder.integer("schema_version", 1);
  builder.integer("seq", static_cast<int64_t>(sequence));
  builder.integer("timestamp_mono_ns", snapshot.now_mono_ns);
  builder.integer("window_ms", snapshot.window_ms);
  {
    JsonBuilder quality;
    quality.boolean("valid", snapshot.quality_valid);
    quality.integer("level", snapshot.quality_level);
    quality.integer("width", snapshot.quality_params.width);
    quality.integer("height", snapshot.quality_params.height);
    quality.integer("fps", snapshot.quality_params.fps);
    quality.integer("bitrate_bps", snapshot.quality_params.bitrate_bps);
    builder.raw("quality", quality.str());
  }
  {
    JsonBuilder video;
    video.integer("frames", static_cast<int64_t>(snapshot.video.frames));
    JsonBuilder stages;
    stages.raw("capture_to_eis", stage_summary_json(snapshot.video.capture_to_eis));
    stages.raw("eis_to_encode", stage_summary_json(snapshot.video.eis_to_encode));
    stages.raw("encode", stage_summary_json(snapshot.video.encode));
    stages.raw("encode_to_send", stage_summary_json(snapshot.video.encode_to_send));
    stages.raw("send_queue", stage_summary_json(snapshot.video.send_queue));
    stages.raw("send", stage_summary_json(snapshot.video.send));
    video.raw("stages_ms", stages.str());
    builder.raw("video", video.str());
  }
  {
    JsonBuilder audio;
    audio.raw("media", audio_media_json(snapshot.audio_media));
    audio.integer(
      "packets_encoded", static_cast<int64_t>(snapshot.audio.packets_encoded));
    audio.integer(
      "packets_sent", static_cast<int64_t>(snapshot.audio.packets_sent));
    audio.integer("bytes_sent", static_cast<int64_t>(snapshot.audio.bytes_sent));
    audio.integer(
      "packets_received", static_cast<int64_t>(snapshot.audio.packets_received));
    audio.integer(
      "bytes_received", static_cast<int64_t>(snapshot.audio.bytes_received));
    JsonBuilder stages;
    stages.raw(
      "capture_to_encode", stage_summary_json(snapshot.audio.capture_to_encode));
    stages.raw(
      "encode_to_send", stage_summary_json(snapshot.audio.encode_to_send));
    audio.raw("stages_ms", stages.str());
    audio.raw(
      "browser_e2e", browser_audio_e2e_json(snapshot.audio_browser_e2e));
    builder.raw("audio", audio.str());
  }
  builder.raw("ai", ai_branch_json(snapshot.ai));
  {
    JsonBuilder rtp;
    rtp.raw("video", rtp_counters_json(snapshot.video_rtp));
    rtp.raw("audio", rtp_counters_json(snapshot.audio_rtp));
    builder.raw("rtp", rtp.str());
  }
  {
    JsonBuilder rtcp;
    rtcp.raw("video", rtcp_counters_json(snapshot.video_rtcp));
    rtcp.raw("audio", rtcp_counters_json(snapshot.audio_rtcp));
    builder.raw("rtcp", rtcp.str());
  }
  builder.raw("browser_e2e", browser_e2e_json(snapshot.browser_e2e));
  builder.raw("clock", clock_offset_json(snapshot.clock));
  builder.raw("frames", frame_table_json(snapshot.frames));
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
