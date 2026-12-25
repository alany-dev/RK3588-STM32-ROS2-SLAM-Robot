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

#include <algorithm>
#include <string>
#include <vector>

#include "robot_webrtc/av/webrtc/av_webrtc_diagnostics.hpp"
#include "robot_webrtc/av/webrtc/av_webrtc_runtime.hpp"

namespace
{
using robot_webrtc::av::AvViewerStatus;
using robot_webrtc::av::AvWebRtcBridgeStatus;
using robot_webrtc::av::AvWebRtcDiagnosticField;
using robot_webrtc::av::AvWebRtcLogSink;
using robot_webrtc::av::AvWebRtcRuntime;
using robot_webrtc::av::AvWebRtcRuntimeConfig;
using robot_webrtc::av::AvWebRtcRuntimeStatus;
using robot_webrtc::av::AvWebRtcRuntimeValidation;
using robot_webrtc::av::av_webrtc_diagnostics_fields;
using robot_webrtc::av::active_controller_from_control_state_json;
using robot_webrtc::av::validate_av_webrtc_runtime_config;

std::string field_value(
  const std::vector<AvWebRtcDiagnosticField> & fields, const std::string & key)
{
  for (const AvWebRtcDiagnosticField & field : fields) {
    if (field.key == key) {
      return field.value;
    }
  }
  return std::string();
}

TEST(AvWebRtcRuntimeTest, InvalidTuningValuesWarnAndFallBackToDefaults)
{
  AvWebRtcRuntimeConfig raw;
  raw.bridge.max_viewers = 9;
  raw.bridge.max_queue_bytes = 1024;
  raw.bridge.max_track_buffer_bytes = 1;
  raw.bridge.frame_meta_window_ns = 5'000'000'000LL;
  const AvWebRtcRuntimeValidation validated =
    validate_av_webrtc_runtime_config(raw);
  EXPECT_EQ(validated.warnings.size(), 4u);
  EXPECT_EQ(validated.config.bridge.max_viewers, 4u);
  EXPECT_EQ(validated.config.bridge.max_queue_bytes, 4u * 1024u * 1024u);
  EXPECT_EQ(validated.config.bridge.max_track_buffer_bytes, 4u * 1024u * 1024u);
  EXPECT_EQ(validated.config.bridge.frame_meta_window_ns, 1'500'000'000LL);

  AvWebRtcRuntimeConfig good;
  good.bridge.max_viewers = 2;
  good.bridge.max_queue_bytes = 2 * 1024 * 1024;
  good.bridge.max_track_buffer_bytes = 1024 * 1024;
  good.bridge.frame_meta_window_ns = 2'000'000'000LL;
  const AvWebRtcRuntimeValidation accepted =
    validate_av_webrtc_runtime_config(good);
  EXPECT_TRUE(accepted.warnings.empty());
  EXPECT_EQ(accepted.config.bridge.max_viewers, 2u);
  EXPECT_EQ(accepted.config.bridge.frame_meta_window_ns, 2'000'000'000LL);
}

TEST(AvWebRtcRuntimeTest, ExtractsActiveControllerFromControlStateJson)
{
  EXPECT_EQ(
    active_controller_from_control_state_json(
      "{\"active_controller_id\":\"session-a\",\"authority_mode\":\"remote\"}"),
    "session-a");
  EXPECT_EQ(
    active_controller_from_control_state_json(
      "{\"active_controller_id\":\"\"}"),
    "");
  EXPECT_EQ(
    active_controller_from_control_state_json(
      "{\"authority_mode\":\"auto\"}"),
    "");
  EXPECT_EQ(active_controller_from_control_state_json("not json"), "");
  EXPECT_EQ(active_controller_from_control_state_json(""), "");
  EXPECT_EQ(
    active_controller_from_control_state_json(
      "{\"active_controller_id\":42}"),
    "");
}

TEST(AvWebRtcRuntimeTest, DisabledRuntimeReportsDisabledStatus)
{
  AvWebRtcRuntimeConfig config;
  config.streaming = false;
  AvWebRtcRuntime runtime(config, nullptr);
  runtime.start();
  runtime.poll(1'000'000);
  const AvWebRtcRuntimeStatus status = runtime.status();
  EXPECT_FALSE(status.streaming);
  EXPECT_FALSE(status.signaling_configured);
  EXPECT_EQ(status.signaling_state, "disabled");
  EXPECT_EQ(runtime.viewer_count(), 0u);
  runtime.stop();

  AvWebRtcRuntimeConfig no_url;
  no_url.streaming = true;
  AvWebRtcRuntime runtime_no_url(no_url, nullptr);
  runtime_no_url.start();
  EXPECT_EQ(runtime_no_url.status().signaling_state, "disabled");
  runtime_no_url.stop();

  AvWebRtcRuntimeConfig missing_credentials;
  missing_credentials.streaming = true;
  missing_credentials.signaling_url = "ws://127.0.0.1:9/ws";
  AvWebRtcRuntime runtime_missing(missing_credentials, nullptr);
  runtime_missing.start();
  const AvWebRtcRuntimeStatus missing_status = runtime_missing.status();
  EXPECT_EQ(missing_status.signaling_error, "signaling_credentials_missing");
  EXPECT_EQ(missing_status.signaling_state, "disabled");
  runtime_missing.stop();
}

TEST(AvWebRtcRuntimeTest, DiagnosticsExposeSessionViewerAndCloseFields)
{
  AvWebRtcRuntimeStatus status;
  status.streaming = true;
  status.signaling_configured = true;
  status.signaling_state = "ready";
  status.bridge.session.max_viewers = 4;
  status.bridge.session.viewers = 1;
  status.bridge.session.frames_sent = 12;
  status.bridge.session.keyframes_sent = 2;
  status.bridge.frame_meta_records = 12;
  status.bridge.frame_meta_buffer_size = 10;
  status.bridge.viewers_closed = 3;
  status.bridge.last_closed_session = "b9";
  status.bridge.last_closed_reason = "pc_failed";
  status.bridge.media_configs_failed = 1;
  AvViewerStatus viewer;
  viewer.session_id = "b1";
  viewer.role = "operator";
  viewer.track_open = true;
  viewer.control_open = true;
  viewer.frames_sent = 12;
  status.bridge.session.viewer_list.push_back(viewer);

  const std::vector<AvWebRtcDiagnosticField> fields =
    av_webrtc_diagnostics_fields(status);
  EXPECT_EQ(field_value(fields, "webrtc.signaling_state"), "ready");
  EXPECT_EQ(field_value(fields, "webrtc.viewers"), "1");
  EXPECT_EQ(field_value(fields, "webrtc.frames_sent"), "12");
  EXPECT_EQ(field_value(fields, "webrtc.frame_meta_buffer_records"), "10");
  EXPECT_EQ(field_value(fields, "webrtc.viewers_closed"), "3");
  EXPECT_EQ(field_value(fields, "webrtc.last_closed_reason"), "pc_failed");
  EXPECT_EQ(field_value(fields, "webrtc.media_configs_failed"), "1");
  EXPECT_EQ(field_value(fields, "webrtc.viewer.b1.role"), "operator");
  EXPECT_EQ(field_value(fields, "webrtc.viewer.b1.track_open"), "true");
  EXPECT_EQ(field_value(fields, "webrtc.viewer.b1.frames_sent"), "12");
}
}  // namespace
