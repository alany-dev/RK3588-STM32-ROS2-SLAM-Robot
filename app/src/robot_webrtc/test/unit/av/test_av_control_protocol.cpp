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
#include <gtest/gtest.h>

#include <string>

#include "robot_webrtc/av/webrtc/av_control_protocol.hpp"
#include "robot_webrtc/common/json/json_object.hpp"

namespace
{
using robot_webrtc::av::AvControlCommand;
using robot_webrtc::av::AvControlCommandType;
using robot_webrtc::av::AvMediaConfig;
using robot_webrtc::av::AvMediaConfigRequest;
using robot_webrtc::av::AvMediaState;
using robot_webrtc::av::audio_control_ack_json;
using robot_webrtc::av::FrameMetaRecord;
using robot_webrtc::av::control_error_json;
using robot_webrtc::av::frame_meta_json;
using robot_webrtc::av::keyframe_ack_json;
using robot_webrtc::av::media_config_ack_json;
using robot_webrtc::av::media_state_json;
using robot_webrtc::av::parse_av_control_command;
using robot_webrtc::av::resolve_media_config;
using robot_webrtc::common::JsonObject;
using robot_webrtc::common::JsonValue;

bool parse_object(const std::string & json, JsonObject & out)
{
  std::string error;
  return out.parse(json.data(), json.size(), error);
}

std::string string_field(const JsonObject & object, const std::string & key)
{
  JsonValue value;
  if (!object.get(key, value) || !value.is_string()) {
    return std::string();
  }
  return value.text;
}

TEST(AvControlProtocolTest, KeyframeAndE2eReportsAreRecognized)
{
  AvControlCommand command;
  std::string error;
  ASSERT_TRUE(
    parse_av_control_command(
      "{\"type\":\"keyframe_request\"}", command, error)) << error;
  EXPECT_EQ(command.type, AvControlCommandType::kKeyframeRequest);
  ASSERT_TRUE(
    parse_av_control_command(
      "{\"type\":\"e2e_report\",\"packetLoss\":0.01}", command, error));
  EXPECT_EQ(command.type, AvControlCommandType::kE2eReport);
}

TEST(AvControlProtocolTest, MediaConfigParsesPartialFieldsAndAlias)
{
  AvControlCommand command;
  std::string error;
  ASSERT_TRUE(
    parse_av_control_command(
      "{\"type\":\"media_config\",\"width\":1280,\"height\":720,\"fps\":24,"
      "\"bitrate\":2500000}", command, error)) << error;
  ASSERT_EQ(command.type, AvControlCommandType::kMediaConfig);
  EXPECT_TRUE(command.media_config.has_width);
  EXPECT_EQ(command.media_config.width, 1280);
  EXPECT_EQ(command.media_config.height, 720);
  EXPECT_TRUE(command.media_config.has_fps);
  EXPECT_EQ(command.media_config.fps, 24);
  EXPECT_TRUE(command.media_config.has_bitrate);
  EXPECT_EQ(command.media_config.bitrate_bps, 2500000);
  ASSERT_TRUE(
    parse_av_control_command(
      "{\"type\":\"media_config\",\"bitrate_bps\":1000000}", command, error));
  EXPECT_TRUE(command.media_config.has_bitrate);
  EXPECT_EQ(command.media_config.bitrate_bps, 1000000);
}

TEST(AvControlProtocolTest, MalformedAndUnknownMessagesAreDistinguished)
{
  AvControlCommand command;
  std::string error;
  EXPECT_FALSE(parse_av_control_command("{not json", command, error));
  EXPECT_FALSE(error.empty());
  EXPECT_FALSE(parse_av_control_command("{\"width\":1}", command, error));
  EXPECT_FALSE(
    parse_av_control_command(
      "{\"type\":\"media_config\",\"width\":12.5}", command, error));
  ASSERT_TRUE(
    parse_av_control_command(
      "{\"type\":\"something_else\"}", command, error));
  EXPECT_EQ(command.type, AvControlCommandType::kUnknown);
  EXPECT_EQ(command.raw_type, "something_else");
}

TEST(AvControlProtocolTest, ResolveMediaConfigValidatesRangesAndKeepsOmittedFields)
{
  AvMediaConfig current;
  current.width = 1536;
  current.height = 864;
  current.fps = 30;
  current.bitrate_bps = 4'000'000;
  AvMediaConfigRequest request;
  request.has_fps = true;
  request.fps = 20;
  AvMediaConfig resolved;
  std::string error;
  ASSERT_TRUE(resolve_media_config(request, current, resolved, error)) << error;
  EXPECT_EQ(resolved.width, 1536);
  EXPECT_EQ(resolved.height, 864);
  EXPECT_EQ(resolved.fps, 20);
  EXPECT_EQ(resolved.bitrate_bps, 4'000'000);

  request.has_width = true;
  request.width = 1280;
  request.has_height = false;
  EXPECT_FALSE(resolve_media_config(request, current, resolved, error));
  request.has_height = true;
  request.height = 720;
  ASSERT_TRUE(resolve_media_config(request, current, resolved, error)) << error;
  EXPECT_EQ(resolved.width, 1280);
  EXPECT_EQ(resolved.height, 720);
  request.width = 1279;
  EXPECT_FALSE(resolve_media_config(request, current, resolved, error));
  request.width = 1280;
  request.fps = 0;
  EXPECT_FALSE(resolve_media_config(request, current, resolved, error));
  request.fps = 61;
  EXPECT_FALSE(resolve_media_config(request, current, resolved, error));
  request.fps = 30;
  request.has_bitrate = true;
  request.bitrate_bps = 99'999;
  EXPECT_FALSE(resolve_media_config(request, current, resolved, error));
  request.bitrate_bps = 100'000;
  ASSERT_TRUE(resolve_media_config(request, current, resolved, error));
}

TEST(AvControlProtocolTest, FrameMetaJsonCarriesRtpEisAndPose)
{
  FrameMetaRecord record;
  record.frame_id = 42;
  record.sequence = 7;
  record.rtp_timestamp = 123456;
  record.capture_ts_mono_ns = 1'000'000'000LL;
  record.ros_stamp_ns = 2'000'000'000LL;
  record.encode_done_ts_mono_ns = 1'050'000'000LL;
  record.width = 1536;
  record.height = 864;
  record.keyframe = true;
  record.camera_model = "imx415_cam0";
  record.ros_frame_id = "mix415_optical_frame";
  record.calibration_version = "cal-v1";
  record.k_stab_version = "kstab-v2";
  record.eis_valid = true;
  record.k_stab[0] = 1000.0F;
  record.virtual_rotation[1] = 0.5F;
  record.source_crop = robot_webrtc::av::CropRect{192, 108, 1536, 864};
  record.warp_rows = 9;
  record.map_from_base.valid = true;
  record.map_from_base.target_frame = "map";
  record.map_from_base.source_frame = "base_link";
  record.map_from_base.stamp_ns = 123;
  record.map_from_base.translation[0] = 1.5;
  record.map_from_base.rotation[3] = 1.0;
  record.base_from_camera.valid = true;
  record.base_from_camera.target_frame = "base_link";
  record.base_from_camera.source_frame = "mix415_optical_frame";

  const std::string json = frame_meta_json(record);
  JsonObject object;
  ASSERT_TRUE(parse_object(json, object)) << json;
  EXPECT_EQ(string_field(object, "type"), "frame_meta");
  JsonValue value;
  ASSERT_TRUE(object.get("frame_id", value));
  EXPECT_DOUBLE_EQ(value.number, 42.0);
  ASSERT_TRUE(object.get("rtp_timestamp", value));
  EXPECT_DOUBLE_EQ(value.number, 123456.0);
  ASSERT_TRUE(object.get("capture_ts_mono_ns", value));
  EXPECT_DOUBLE_EQ(value.number, 1'000'000'000.0);
  ASSERT_TRUE(object.get("keyframe", value));
  EXPECT_TRUE(value.boolean);
  EXPECT_EQ(string_field(object, "k_stab_version"), "kstab-v2");
  ASSERT_TRUE(object.get("eis", value));
  ASSERT_TRUE(value.is_object());
  JsonObject eis;
  std::string parse_error;
  ASSERT_TRUE(eis.parse(value.text.data(), value.text.size(), parse_error))
    << value.text;
  ASSERT_TRUE(eis.get("valid", value));
  EXPECT_TRUE(value.boolean);
  ASSERT_TRUE(eis.get("k_stab", value));
  EXPECT_NE(value.text.find("1000"), std::string::npos) << value.text;
  ASSERT_TRUE(eis.get("source_crop", value));
  EXPECT_EQ(value.text, "[192,108,1536,864]");
  ASSERT_TRUE(object.get("pose", value));
  JsonObject pose;
  ASSERT_TRUE(pose.parse(value.text.data(), value.text.size(), parse_error));
  ASSERT_TRUE(pose.get("map_from_base", value));
  EXPECT_NE(value.text.find("\"translation\":[1.5,0,0]"), std::string::npos)
    << value.text;
  EXPECT_NE(value.text.find("\"source_frame\":\"base_link\""), std::string::npos)
    << value.text;
}

TEST(AvControlProtocolTest, StateAckAndErrorJsonAreParseable)
{
  AvMediaState state;
  state.encoder = "mpp";
  state.width = 1536;
  state.height = 864;
  state.fps = 30;
  state.bitrate_bps = 4'000'000;
  state.gop_frames = 30;
  state.viewers = 2;
  state.max_viewers = 4;
  state.encoding = true;
  JsonObject object;
  ASSERT_TRUE(parse_object(media_state_json(state), object));
  EXPECT_EQ(string_field(object, "type"), "media_state");
  EXPECT_EQ(string_field(object, "encoder"), "mpp");
  JsonValue value;
  ASSERT_TRUE(object.get("viewers", value));
  EXPECT_DOUBLE_EQ(value.number, 2.0);
  ASSERT_TRUE(object.get("encoding", value));
  EXPECT_TRUE(value.boolean);
  ASSERT_TRUE(parse_object(media_config_ack_json(true, state, ""), object));
  EXPECT_EQ(string_field(object, "type"), "media_config_ack");
  ASSERT_TRUE(object.get("ok", value));
  EXPECT_TRUE(value.boolean);
  ASSERT_TRUE(parse_object(media_config_ack_json(false, state, "forbidden"), object));
  EXPECT_EQ(string_field(object, "error"), "forbidden");
  ASSERT_TRUE(parse_object(keyframe_ack_json(true), object));
  EXPECT_EQ(string_field(object, "type"), "keyframe_ack");
  ASSERT_TRUE(parse_object(control_error_json("unsupported_type", "x"), object));
  EXPECT_EQ(string_field(object, "error"), "unsupported_type");
}
TEST(AvControlProtocolTest, AudioControlParsesFieldsAndAliases)
{
  AvControlCommand command;
  std::string error;
  ASSERT_TRUE(
    parse_av_control_command(
      "{\"type\":\"audio_control\",\"ptt\":true,"
      "\"mic_muted\":true,\"speaker_muted\":false,"
      "\"volume\":0.4}", command, error)) << error;
  ASSERT_EQ(command.type, AvControlCommandType::kAudioControl);
  EXPECT_TRUE(command.audio_control.has_ptt_active);
  EXPECT_TRUE(command.audio_control.ptt_active);
  EXPECT_TRUE(command.audio_control.has_mic_muted);
  EXPECT_TRUE(command.audio_control.mic_muted);
  EXPECT_TRUE(command.audio_control.has_speaker_muted);
  EXPECT_FALSE(command.audio_control.speaker_muted);
  EXPECT_TRUE(command.audio_control.has_volume);
  EXPECT_DOUBLE_EQ(command.audio_control.volume, 0.4);
  EXPECT_FALSE(command.audio_control.has_ptt_mode);
  ASSERT_TRUE(
    parse_av_control_command(
      "{\"type\":\"audio_control\",\"ptt_active\":false,"
      "\"ptt_mode\":false}", command, error)) << error;
  EXPECT_TRUE(command.audio_control.has_ptt_active);
  EXPECT_FALSE(command.audio_control.ptt_active);
  EXPECT_TRUE(command.audio_control.has_ptt_mode);
  EXPECT_FALSE(command.audio_control.ptt_mode);
  EXPECT_FALSE(
    parse_av_control_command("{\"type\":\"audio_control\"}", command, error));
  EXPECT_FALSE(
    parse_av_control_command(
      "{\"type\":\"audio_control\",\"ptt\":1}", command, error));
  EXPECT_FALSE(
    parse_av_control_command(
      "{\"type\":\"audio_control\",\"volume\":\"loud\"}",
      command, error));
  // Range is enforced when the request is applied, not by the parser.
  ASSERT_TRUE(
    parse_av_control_command(
      "{\"type\":\"audio_control\",\"volume\":1.5}", command, error));
  EXPECT_DOUBLE_EQ(command.audio_control.volume, 1.5);
}

TEST(AvControlProtocolTest, MediaStateAndAudioAckCarryAudioState)
{
  AvMediaState state;
  state.encoder = "mpp";
  state.audio.enabled = true;
  state.audio.available = true;
  state.audio.degraded = true;
  state.audio.ptt_active = true;
  state.audio.volume = 0.5;
  state.audio.device = "hw:0,0";
  JsonObject object;
  ASSERT_TRUE(parse_object(media_state_json(state), object));
  JsonValue audio_value;
  ASSERT_TRUE(object.get("audio", audio_value));
  ASSERT_TRUE(audio_value.is_object());
  JsonObject audio;
  std::string parse_error;
  ASSERT_TRUE(
    audio.parse(audio_value.text.data(), audio_value.text.size(), parse_error))
    << parse_error << audio_value.text;
  ASSERT_TRUE(audio.get("enabled", audio_value));
  EXPECT_TRUE(audio_value.boolean);
  ASSERT_TRUE(audio.get("degraded", audio_value));
  EXPECT_TRUE(audio_value.boolean);
  ASSERT_TRUE(audio.get("ptt_active", audio_value));
  EXPECT_TRUE(audio_value.boolean);
  ASSERT_TRUE(audio.get("volume", audio_value));
  EXPECT_DOUBLE_EQ(audio_value.number, 0.5);
  ASSERT_TRUE(audio.get("device", audio_value));
  EXPECT_EQ(audio_value.text, "hw:0,0");
  ASSERT_TRUE(
    parse_object(
      audio_control_ack_json(false, state.audio, "forbidden"), object));
  EXPECT_EQ(string_field(object, "type"), "audio_control_ack");
  ASSERT_TRUE(object.get("ok", audio_value));
  EXPECT_FALSE(audio_value.boolean);
  EXPECT_EQ(string_field(object, "error"), "forbidden");
  ASSERT_TRUE(object.get("audio", audio_value));
  JsonObject ack_audio;
  ASSERT_TRUE(
    ack_audio.parse(audio_value.text.data(), audio_value.text.size(), parse_error));
  ASSERT_TRUE(ack_audio.get("ptt_active", audio_value));
  EXPECT_TRUE(audio_value.boolean);
}
}  // namespace
