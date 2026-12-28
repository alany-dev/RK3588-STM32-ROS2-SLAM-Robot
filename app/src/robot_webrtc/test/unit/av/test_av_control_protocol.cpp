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
using robot_webrtc::av::BrowserAudioE2eMetrics;
using robot_webrtc::av::BrowserE2eMetrics;
using robot_webrtc::av::keyframe_ack_json;
using robot_webrtc::av::media_config_ack_json;
using robot_webrtc::av::media_state_json;
using robot_webrtc::av::media_stats_json;
using robot_webrtc::av::MediaStatsSnapshot;
using robot_webrtc::av::pong_json;
using robot_webrtc::av::quality_level_json;
using robot_webrtc::av::StageLatencySummary;
using robot_webrtc::av::VideoFrameDetail;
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

TEST(AvControlProtocolTest, E2eReportParsesVideoAudioAndClockFields)
{
  AvControlCommand command;
  std::string error;
  ASSERT_TRUE(
    parse_av_control_command(
      "{\"type\":\"e2e_report\",\"timestamp\":\"t\","
      "\"jitterBuffer\":10.5,\"decode\":5.25,\"videoBuffer\":20,"
      "\"totalPlayback\":35.75,\"rtt\":30,\"packetLoss\":0.08,"
      "\"fps\":29.5,\"framesDecoded\":100,\"framesDropped\":3,"
      "\"reportCount\":7,\"clockOffset\":123.4,"
      "\"clockOffsetUncertainty\":0.8,\"clockOffsetSamples\":10,"
      "\"e2eMs\":88.5,\"e2eSamples\":[80.5,88.5,95.25],"
      "\"audio\":{\"e2e\":185,\"jitterBuffer\":60,\"decode\":12.5,"
      "\"playout\":20,\"fps\":50,\"packetsReceived\":500,"
      "\"packetsLost\":1}}", command, error)) << error;
  ASSERT_EQ(command.type, AvControlCommandType::kE2eReport);
  EXPECT_TRUE(command.e2e.has_timestamp);
  EXPECT_EQ(command.e2e.timestamp, "t");
  EXPECT_DOUBLE_EQ(command.e2e.jitter_buffer_ms, 10.5);
  EXPECT_DOUBLE_EQ(command.e2e.decode_ms, 5.25);
  EXPECT_DOUBLE_EQ(command.e2e.video_buffer_ms, 20.0);
  EXPECT_DOUBLE_EQ(command.e2e.total_playback_ms, 35.75);
  EXPECT_DOUBLE_EQ(command.e2e.rtt_ms, 30.0);
  EXPECT_DOUBLE_EQ(command.e2e.packet_loss, 0.08);
  EXPECT_DOUBLE_EQ(command.e2e.fps, 29.5);
  EXPECT_EQ(command.e2e.frames_decoded, 100u);
  EXPECT_EQ(command.e2e.frames_dropped, 3u);
  EXPECT_EQ(command.e2e.report_count, 7u);
  EXPECT_TRUE(command.e2e.has_clock_offset);
  EXPECT_DOUBLE_EQ(command.e2e.clock_offset_ms, 123.4);
  EXPECT_TRUE(command.e2e.has_clock_uncertainty);
  EXPECT_DOUBLE_EQ(command.e2e.clock_offset_uncertainty_ms, 0.8);
  EXPECT_EQ(command.e2e.clock_offset_samples, 10u);
  EXPECT_TRUE(command.e2e.has_e2e_ms);
  EXPECT_DOUBLE_EQ(command.e2e.e2e_ms, 88.5);
  ASSERT_EQ(command.e2e.e2e_samples_ms.size(), 3u);
  EXPECT_DOUBLE_EQ(command.e2e.e2e_samples_ms[0], 80.5);
  EXPECT_DOUBLE_EQ(command.e2e.e2e_samples_ms[2], 95.25);
  ASSERT_TRUE(command.e2e.audio.valid);
  EXPECT_DOUBLE_EQ(command.e2e.audio.e2e_ms, 185.0);
  EXPECT_DOUBLE_EQ(command.e2e.audio.jitter_buffer_ms, 60.0);
  EXPECT_DOUBLE_EQ(command.e2e.audio.decode_ms, 12.5);
  EXPECT_DOUBLE_EQ(command.e2e.audio.playout_ms, 20.0);
  EXPECT_DOUBLE_EQ(command.e2e.audio.fps, 50.0);
  EXPECT_EQ(command.e2e.audio.packets_received, 500u);
  EXPECT_EQ(command.e2e.audio.packets_lost, 1u);

  EXPECT_FALSE(
    parse_av_control_command(
      "{\"type\":\"e2e_report\",\"rtt\":\"bad\"}", command, error));
  EXPECT_FALSE(
    parse_av_control_command(
      "{\"type\":\"e2e_report\",\"audio\":42}", command, error));
  EXPECT_FALSE(
    parse_av_control_command(
      "{\"type\":\"e2e_report\",\"framesDropped\":-1}",
      command, error));
  EXPECT_FALSE(
    parse_av_control_command(
      "{\"type\":\"e2e_report\",\"e2eSamples\":42}", command, error));
  EXPECT_FALSE(
    parse_av_control_command(
      "{\"type\":\"e2e_report\",\"e2eSamples\":[80,\"bad\"]}",
      command, error));
  // Missing fields are allowed and default to zero.
  ASSERT_TRUE(
    parse_av_control_command("{\"type\":\"e2e_report\"}", command, error));
  EXPECT_EQ(command.e2e.frames_decoded, 0u);
  EXPECT_FALSE(command.e2e.audio.valid);
}

TEST(AvControlProtocolTest, E2eSamplesAcceptUpToReportLimitAndRejectOverflow)
{
  auto report_with_samples = [](size_t count) {
      std::string json = "{\"type\":\"e2e_report\",\"e2eSamples\":[";
      for (size_t i = 0; i < count; ++i) {
        if (i != 0) {
          json += ",";
        }
        json += "80.5";
      }
      json += "]}";
      return json;
    };
  AvControlCommand command;
  std::string error;
  ASSERT_TRUE(parse_av_control_command(
      report_with_samples(robot_webrtc::av::kMaxE2eSamplesPerReport),
      command, error)) << error;
  EXPECT_EQ(
    command.e2e.e2e_samples_ms.size(),
    robot_webrtc::av::kMaxE2eSamplesPerReport);
  EXPECT_EQ(robot_webrtc::av::kMaxE2eSamplesPerReport, 512u);
  EXPECT_FALSE(parse_av_control_command(
      report_with_samples(robot_webrtc::av::kMaxE2eSamplesPerReport + 1),
      command, error));
}

TEST(AvControlProtocolTest, PingParsesAndPongEchoesTimes)
{
  AvControlCommand command;
  std::string error;
  ASSERT_TRUE(
    parse_av_control_command(
      "{\"type\":\"ping\",\"t0\":123.5}", command, error)) << error;
  EXPECT_EQ(command.type, AvControlCommandType::kPing);
  EXPECT_DOUBLE_EQ(command.ping_t0_ms, 123.5);
  EXPECT_FALSE(
    parse_av_control_command("{\"type\":\"ping\"}", command, error));
  EXPECT_FALSE(
    parse_av_control_command(
      "{\"type\":\"ping\",\"t0\":\"x\"}", command, error));
  JsonObject object;
  ASSERT_TRUE(parse_object(pong_json(123.5, 456.25), object));
  EXPECT_EQ(string_field(object, "type"), "pong");
  JsonValue value;
  ASSERT_TRUE(object.get("t0", value));
  EXPECT_DOUBLE_EQ(value.number, 123.5);
  ASSERT_TRUE(object.get("t1", value));
  EXPECT_DOUBLE_EQ(value.number, 456.25);
}

TEST(AvControlProtocolTest, MediaStatsJsonCarriesAllSections)
{
  MediaStatsSnapshot snapshot;
  snapshot.now_mono_ns = 9'000'000'000LL;
  snapshot.window_ms = 5000;
  snapshot.quality_valid = true;
  snapshot.quality_level = 2;
  snapshot.quality_params = {1024, 576, 15, 2'000'000};
  snapshot.video.frames = 30;
  snapshot.video.capture_to_eis = StageLatencySummary{30, 4, 3, 2, 5, 6};
  snapshot.video.eis_to_encode = StageLatencySummary{30, 2, 2, 1, 3, 4};
  snapshot.video.encode = StageLatencySummary{30, 9, 8, 7, 12, 14};
  snapshot.video.encode_to_send = StageLatencySummary{30, 1, 1, 1, 2, 2};
  snapshot.video.send_queue = StageLatencySummary{30, 1, 1, 1, 2, 2};
  snapshot.video.send = StageLatencySummary{30, 0.5, 0.5, 0.4, 0.8, 1.0};
  snapshot.audio.packets_encoded = 100;
  snapshot.audio.packets_sent = 99;
  snapshot.audio.bytes_sent = 8000;
  snapshot.audio.capture_to_encode = StageLatencySummary{99, 13, 13, 12, 14, 15};
  snapshot.audio.encode_to_send = StageLatencySummary{99, 1, 1, 1, 2, 2};
  snapshot.audio_media.enabled = true;
  snapshot.audio_media.available = true;
  snapshot.audio_media.ptt_active = true;
  snapshot.ai.available = false;
  snapshot.ai.seg = StageLatencySummary{0, 0, 0, 0, 0, 0};
  snapshot.ai.frames_dropped_ttl = 2;
  snapshot.ai.dispatch_wait = StageLatencySummary{3, 1, 1, 1, 2, 3};
  snapshot.ai.total = StageLatencySummary{3, 90, 80, 70, 95, 100};
  snapshot.video_rtp.packets_sent = 120;
  snapshot.video_rtp.bytes_sent = 90000;
  snapshot.audio_rtp.packets_sent = 99;
  snapshot.audio_rtp.packets_received = 4;
  snapshot.video_rtcp.sr_sent = 3;
  snapshot.video_rtcp.rr_received = 2;
  snapshot.video_rtcp.report_valid = true;
  snapshot.video_rtcp.last_fraction_lost = 0.05;
  snapshot.video_rtcp.last_jitter_ms = 8.0;
  snapshot.browser_e2e.valid = true;
  snapshot.browser_e2e.session_id = "op-1";
  snapshot.browser_e2e.report_count = 9;
  snapshot.browser_e2e.rtt_ms = 30;
  snapshot.browser_e2e.packet_loss = 0.01;
  snapshot.browser_e2e.e2e = StageLatencySummary{120, 185, 180, 170, 205, 230};
  snapshot.audio_browser_e2e.valid = true;
  snapshot.audio_browser_e2e.e2e_ms = 185;
  snapshot.clock.valid = true;
  snapshot.clock.offset_ms = 123.4;
  snapshot.clock.uncertainty_ms = 0.8;
  snapshot.clock.samples = 10;

  const std::string json = media_stats_json(snapshot, 7);
  JsonObject root;
  ASSERT_TRUE(parse_object(json, root)) << json;
  EXPECT_EQ(string_field(root, "type"), "media_stats");
  JsonValue value;
  ASSERT_TRUE(root.get("seq", value));
  EXPECT_DOUBLE_EQ(value.number, 7.0);
  ASSERT_TRUE(root.get("window_ms", value));
  EXPECT_DOUBLE_EQ(value.number, 5000.0);
  ASSERT_TRUE(root.get("quality", value));
  EXPECT_NE(value.text.find("\"level\":2"), std::string::npos);
  ASSERT_TRUE(root.get("video", value));
  EXPECT_NE(value.text.find("capture_to_eis"), std::string::npos);
  EXPECT_NE(value.text.find("encode_to_send"), std::string::npos);
  EXPECT_NE(value.text.find("send_queue"), std::string::npos);
  EXPECT_NE(value.text.find("\"send\":{"), std::string::npos);
  ASSERT_TRUE(root.get("audio", value));
  EXPECT_NE(value.text.find("capture_to_encode"), std::string::npos);
  EXPECT_NE(value.text.find("browser_e2e"), std::string::npos);
  EXPECT_NE(value.text.find("\"e2e_ms\":185.0000"), std::string::npos);
  ASSERT_TRUE(root.get("ai", value));
  EXPECT_NE(value.text.find("\"available\":false"), std::string::npos);
  EXPECT_NE(value.text.find("postprocess"), std::string::npos);
  EXPECT_NE(value.text.find("fusion"), std::string::npos);
  EXPECT_NE(value.text.find("publish"), std::string::npos);
  EXPECT_NE(value.text.find("compensation"), std::string::npos);
  EXPECT_NE(value.text.find("total"), std::string::npos);
  EXPECT_NE(value.text.find("\"frames_dropped_ttl\":2"), std::string::npos);
  ASSERT_TRUE(root.get("rtp", value));
  EXPECT_NE(value.text.find("\"packets_sent\":120"), std::string::npos);
  ASSERT_TRUE(root.get("rtcp", value));
  EXPECT_NE(value.text.find("\"sr_sent\":3"), std::string::npos);
  EXPECT_NE(value.text.find("\"rr_received\":2"), std::string::npos);
  ASSERT_TRUE(root.get("browser_e2e", value));
  EXPECT_NE(value.text.find("\"rtt_ms\":30.0000"), std::string::npos);
  EXPECT_NE(value.text.find("\"packet_loss_percent\":1.0000"), std::string::npos);
  EXPECT_NE(value.text.find("\"e2e_ms\":{"), std::string::npos);
  EXPECT_NE(value.text.find("\"p95_ms\":205.0000"), std::string::npos);
  ASSERT_TRUE(root.get("clock", value));
  EXPECT_NE(value.text.find("\"offset_ms\":123.4000"), std::string::npos);
  EXPECT_NE(value.text.find("\"uncertainty_ms\":0.8000"), std::string::npos);

  JsonObject quality;
  ASSERT_TRUE(
    parse_object(
      quality_level_json(2, {1024, 576, 15, 2'000'000}, "bad_window"),
      quality));
  EXPECT_EQ(string_field(quality, "type"), "quality_level");
  ASSERT_TRUE(quality.get("level", value));
  EXPECT_DOUBLE_EQ(value.number, 2.0);
  EXPECT_EQ(string_field(quality, "reason"), "bad_window");
}

TEST(AvControlProtocolTest, MediaStatsFrameTableIsCompactAndUnderEightKilobytes)
{
  MediaStatsSnapshot snapshot;
  snapshot.now_mono_ns = 9'000'000'000LL;
  snapshot.video.frames = 3000;
  snapshot.video.capture_to_eis = StageLatencySummary{150, 3, 3, 2, 5, 6};
  snapshot.video.eis_to_encode = StageLatencySummary{150, 2, 2, 1, 3, 4};
  snapshot.video.encode = StageLatencySummary{150, 9, 8, 7, 12, 14};
  snapshot.video.encode_to_send = StageLatencySummary{150, 1, 1, 1, 2, 2};
  snapshot.video.send_queue = StageLatencySummary{150, 1, 1, 1, 2, 2};
  snapshot.video.send = StageLatencySummary{150, 0.5, 0.5, 0.4, 0.8, 1.0};
  snapshot.ai.available = true;
  snapshot.ai.frames = 600;
  snapshot.ai.frames_dropped_ttl = 3;
  for (StageLatencySummary * stage : {
      &snapshot.ai.dispatch_wait, &snapshot.ai.seg_prepare, &snapshot.ai.seg,
      &snapshot.ai.depth_prepare, &snapshot.ai.depth, &snapshot.ai.join_wait,
      &snapshot.ai.postprocess, &snapshot.ai.tracking, &snapshot.ai.fusion,
      &snapshot.ai.compensation, &snapshot.ai.publish, &snapshot.ai.total})
  {
    *stage = StageLatencySummary{600, 12.5, 13.25, 11.75, 20.5, 25.75};
  }
  snapshot.browser_e2e.valid = true;
  snapshot.browser_e2e.session_id = "op-1";
  snapshot.browser_e2e.e2e = StageLatencySummary{150, 185, 180, 170, 205, 230};
  snapshot.clock.valid = true;
  snapshot.clock.offset_ms = 123456.789;
  snapshot.clock.uncertainty_ms = 0.8;
  snapshot.clock.samples = 10;
  for (uint64_t i = 0; i < 30; ++i) {
    VideoFrameDetail frame;
    frame.frame_id = 1000 + i;
    frame.rtp_timestamp = 1234567890u + static_cast<uint32_t>(i) * 3000u;
    frame.capture_ts_mono_ns = 123456789012345LL + static_cast<int64_t>(i) * 33333333LL;
    frame.eis_done_ts_mono_ns = frame.capture_ts_mono_ns + 2'500'000LL;
    frame.encode_submit_ts_mono_ns = frame.capture_ts_mono_ns + 3'500'000LL;
    frame.encode_done_ts_mono_ns = frame.capture_ts_mono_ns + 9'500'000LL;
    frame.send_ts_mono_ns = frame.capture_ts_mono_ns + 10'500'000LL;
    frame.send_done_ts_mono_ns = frame.capture_ts_mono_ns + 11'000'000LL;
    frame.keyframe = i == 0;
    frame.bytes = 12345;
    snapshot.frames.push_back(frame);
  }
  const std::string json = media_stats_json(snapshot, 42);
  EXPECT_LT(json.size(), 8192u);
  JsonObject root;
  ASSERT_TRUE(parse_object(json, root)) << json;
  JsonValue frames;
  ASSERT_TRUE(root.get("frames", frames));
  EXPECT_EQ(frames.text.front(), '[');
  EXPECT_NE(frames.text.find("\"id\":1029"), std::string::npos);
  EXPECT_NE(frames.text.find("\"rtp\":1234654890"), std::string::npos);
  EXPECT_NE(frames.text.find("\"cap\":123457755.68"), std::string::npos);
  EXPECT_NE(frames.text.find("\"s1\":123457766.68"), std::string::npos);
}

TEST(AvControlProtocolTest, MediaStateCarriesQualityLevel)
{
  AvMediaState state;
  state.quality_level = 3;
  JsonObject object;
  ASSERT_TRUE(parse_object(media_state_json(state), object));
  JsonValue value;
  ASSERT_TRUE(object.get("quality_level", value));
  EXPECT_DOUBLE_EQ(value.number, 3.0);
}
}  // namespace
