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
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL
// THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
// THE SOFTWARE.
#include <gtest/gtest.h>

#include <string>
#include <vector>

#include "robot_webrtc/av/audio/audio_config.hpp"
#include "robot_webrtc/av/audio/audio_diagnostics.hpp"
#include "robot_webrtc/av/audio/audio_policy.hpp"
#include "robot_webrtc/common/json/json_object.hpp"

namespace
{
using robot_webrtc::av::AudioConfig;
using robot_webrtc::av::AudioConfigValidation;
using robot_webrtc::av::AudioDegradeState;
using robot_webrtc::av::AudioDiagnosticField;
using robot_webrtc::av::AudioMediaState;
using robot_webrtc::av::AudioPttPolicy;
using robot_webrtc::av::AudioStatus;
using robot_webrtc::av::audio_buffer_ms;
using robot_webrtc::av::audio_diagnostics_fields;
using robot_webrtc::av::audio_media_state_from_status;
using robot_webrtc::av::audio_period_ms;
using robot_webrtc::av::audio_state_json;
using robot_webrtc::av::validate_audio_config;
using robot_webrtc::av::volume_percent_to_raw;
using robot_webrtc::common::JsonObject;
using robot_webrtc::common::JsonValue;

std::string field_value(
  const std::vector<AudioDiagnosticField> & fields, const std::string & key)
{
  for (const AudioDiagnosticField & field : fields) {
    if (field.key == key) {
      return field.value;
    }
  }
  return std::string();
}

TEST(AudioPolicyTest, VolumePercentMapsLinearAmplitudeToPcmRaw)
{
  EXPECT_EQ(volume_percent_to_raw(0, 0, 192, 0.5), 0);
  EXPECT_EQ(volume_percent_to_raw(100, 0, 192, 0.5), 192);
  // 40% linear amplitude is -8 dB: 192 - 8 / 0.5 = 176, not 77.
  EXPECT_EQ(volume_percent_to_raw(40, 0, 192, 0.5), 176);
  EXPECT_EQ(volume_percent_to_raw(50, 0, 192, 0.5), 180);
  EXPECT_EQ(volume_percent_to_raw(-5, 0, 192, 0.5), 0);
  EXPECT_EQ(volume_percent_to_raw(200, 0, 192, 0.5), 192);
  EXPECT_EQ(volume_percent_to_raw(40, 0, 192, 0.0), 0);
}

TEST(AudioPolicyTest, HalfDuplexMutesMicOnlyWhenAecUnavailableAndPlaying)
{
  AudioDegradeState state;
  EXPECT_FALSE(state.degraded());
  EXPECT_FALSE(state.mic_muted());
  state.playback_active = true;
  EXPECT_FALSE(state.degraded());
  EXPECT_FALSE(state.mic_muted());
  state.aec_available = false;
  EXPECT_TRUE(state.degraded());
  EXPECT_TRUE(state.mic_muted());
  state.playback_active = false;
  EXPECT_TRUE(state.degraded());
  EXPECT_FALSE(state.mic_muted());
}

TEST(AudioPolicyTest, PttGatesOnlyBrowserToRobotAudio)
{
  AudioPttPolicy policy;
  EXPECT_TRUE(policy.ptt_mode);
  EXPECT_FALSE(policy.browser_audio_allowed());
  policy.ptt_active = true;
  EXPECT_TRUE(policy.browser_audio_allowed());
  policy.speaker_muted = true;
  EXPECT_FALSE(policy.browser_audio_allowed());
  policy.speaker_muted = false;
  policy.ptt_mode = false;
  policy.ptt_active = false;
  EXPECT_TRUE(policy.browser_audio_allowed());
}

TEST(AudioConfigTest, DefaultsMatchBoardBaseline)
{
  const AudioConfig config;
  EXPECT_TRUE(config.enabled);
  EXPECT_EQ(config.device, "hw:0,0");
  EXPECT_EQ(config.fallback_device, "plughw:0,0");
  EXPECT_EQ(config.mixer_device, "hw:0");
  EXPECT_EQ(config.sample_rate, 48000);
  EXPECT_EQ(config.channels, 2);
  EXPECT_EQ(config.period_frames, 960);
  EXPECT_EQ(config.periods, 4);
  EXPECT_EQ(config.prefill_periods, 4);
  EXPECT_EQ(config.volume_control, "PCM");
  EXPECT_EQ(config.volume_percent, 100);
  EXPECT_EQ(config.capture_gain_raw, 3);
  EXPECT_TRUE(config.ptt_mode);
  EXPECT_TRUE(config.aec_enabled);
  EXPECT_EQ(config.aec_delay_ms, 81);
  EXPECT_EQ(config.opus_bitrate_bps, 32000);
  EXPECT_EQ(config.opus_complexity, 5);
  EXPECT_TRUE(config.opus_fec);
  EXPECT_FALSE(config.opus_dtx);
  EXPECT_EQ(config.state_topic, "/robot_webrtc/audio_state");
  EXPECT_EQ(audio_period_ms(config), 20);
  EXPECT_EQ(audio_buffer_ms(config), 80);
}

TEST(AudioConfigTest, ValidDefaultsProduceNoWarnings)
{
  const AudioConfigValidation validation = validate_audio_config(AudioConfig{});
  EXPECT_TRUE(validation.warnings.empty());
}

TEST(AudioConfigTest, InvalidValuesWarnAndFallBackToDefaults)
{
  AudioConfig raw;
  raw.device.clear();
  raw.fallback_device.clear();
  raw.mixer_device.clear();
  raw.volume_control.clear();
  raw.capture_mute_control.clear();
  raw.capture_mute_fallback_control.clear();
  raw.capture_gain_left_control.clear();
  raw.capture_gain_right_control.clear();
  raw.state_topic.clear();
  raw.sample_rate = 44100;
  raw.channels = 1;
  raw.period_frames = 1000;
  raw.periods = 1;
  raw.prefill_periods = 9;
  raw.half_duplex_hangover_periods = 100;
  raw.volume_raw_min = 10;
  raw.volume_raw_max = 5;
  raw.volume_db_step = 0.0;
  raw.volume_percent = 200;
  raw.capture_gain_raw = 20;
  raw.aec_delay_ms = -1;
  raw.aec_failure_threshold = 0;
  raw.opus_bitrate_bps = 1000;
  raw.opus_complexity = 11;
  raw.opus_packet_loss_percent = 101;
  raw.remote_queue_packets = 0;
  raw.encoded_queue_packets = 0;
  raw.max_packet_bytes = 10;
  raw.max_consecutive_failures = 0;
  raw.reopen_backoff_ms = -1;
  const AudioConfig defaults;
  const AudioConfigValidation validation = validate_audio_config(raw);
  EXPECT_EQ(validation.warnings.size(), 29u);
  const AudioConfig & config = validation.config;
  EXPECT_EQ(config.device, defaults.device);
  EXPECT_EQ(config.fallback_device, defaults.fallback_device);
  EXPECT_EQ(config.mixer_device, defaults.mixer_device);
  EXPECT_EQ(config.volume_control, defaults.volume_control);
  EXPECT_EQ(config.capture_mute_control, defaults.capture_mute_control);
  EXPECT_EQ(
    config.capture_mute_fallback_control,
    defaults.capture_mute_fallback_control);
  EXPECT_EQ(config.capture_gain_left_control, defaults.capture_gain_left_control);
  EXPECT_EQ(
    config.capture_gain_right_control,
    defaults.capture_gain_right_control);
  EXPECT_EQ(config.state_topic, defaults.state_topic);
  EXPECT_EQ(config.sample_rate, 48000);
  EXPECT_EQ(config.channels, 2);
  EXPECT_EQ(config.period_frames, 960);
  EXPECT_EQ(config.periods, 4);
  EXPECT_EQ(config.prefill_periods, 4);
  EXPECT_EQ(
    config.half_duplex_hangover_periods,
    defaults.half_duplex_hangover_periods);
  EXPECT_EQ(config.volume_raw_min, 0);
  EXPECT_EQ(config.volume_raw_max, 192);
  EXPECT_DOUBLE_EQ(config.volume_db_step, 0.5);
  EXPECT_EQ(config.volume_percent, 100);
  EXPECT_EQ(config.capture_gain_raw, 3);
  EXPECT_EQ(config.aec_delay_ms, 81);
  EXPECT_EQ(config.aec_failure_threshold, 3);
  EXPECT_EQ(config.opus_bitrate_bps, 32000);
  EXPECT_EQ(config.opus_complexity, 5);
  EXPECT_EQ(config.opus_packet_loss_percent, 10);
  EXPECT_EQ(config.remote_queue_packets, 10u);
  EXPECT_EQ(config.encoded_queue_packets, 50u);
  EXPECT_EQ(config.max_packet_bytes, 4000u);
  EXPECT_EQ(config.max_consecutive_failures, 3);
  EXPECT_EQ(config.reopen_backoff_ms, 1000);
}

TEST(AudioConfigTest, PrefillClampsToValidPeriodCount)
{
  AudioConfig raw;
  raw.periods = 2;
  raw.prefill_periods = 4;
  const AudioConfigValidation validation = validate_audio_config(raw);
  EXPECT_EQ(validation.warnings.size(), 1u);
  EXPECT_EQ(validation.config.prefill_periods, 2);
}

TEST(AudioDiagnosticsTest, DiagnosticsExposeTelemetryContract)
{
  AudioStatus status;
  status.enabled = true;
  status.available = true;
  status.open = true;
  status.degraded = true;
  status.aec_available = false;
  status.aec_error = "aec_init_failed";
  status.ptt_mode = true;
  status.ptt_active = true;
  status.mic_muted = true;
  status.mic_mute_requested = false;
  status.speaker_muted = false;
  status.volume = 0.4;
  status.device = "plughw:0,0";
  status.fallback_active = true;
  status.capture_xruns = 2;
  status.capture_blocks = 5;
  status.playback_remote_blocks = 3;
  status.playback_silence_blocks = 2;
  status.encoded_packets = 4;
  status.encoded_bytes = 320;
  status.aec_delay_ms = 81;
  status.last_error = "aec_process_failed";
  const std::vector<AudioDiagnosticField> fields =
    audio_diagnostics_fields(status);
  EXPECT_EQ(field_value(fields, "audio.enabled"), "true");
  EXPECT_EQ(field_value(fields, "audio.available"), "true");
  EXPECT_EQ(field_value(fields, "audio.degraded"), "true");
  EXPECT_EQ(field_value(fields, "audio.aec_available"), "false");
  EXPECT_EQ(field_value(fields, "audio.aec_error"), "aec_init_failed");
  EXPECT_EQ(field_value(fields, "audio.ptt_active"), "true");
  EXPECT_EQ(field_value(fields, "audio.mic_muted"), "true");
  EXPECT_EQ(field_value(fields, "audio.mic_mute_requested"), "false");
  EXPECT_EQ(field_value(fields, "audio.speaker_muted"), "false");
  EXPECT_EQ(field_value(fields, "audio.volume"), "0.4");
  EXPECT_EQ(field_value(fields, "audio.device"), "plughw:0,0");
  EXPECT_EQ(field_value(fields, "audio.fallback_active"), "true");
  EXPECT_EQ(field_value(fields, "audio.capture_xruns"), "2");
  EXPECT_EQ(field_value(fields, "audio.capture_blocks"), "5");
  EXPECT_EQ(field_value(fields, "audio.playback_remote_blocks"), "3");
  EXPECT_EQ(field_value(fields, "audio.playback_silence_blocks"), "2");
  EXPECT_EQ(field_value(fields, "audio.encoded_packets"), "4");
  EXPECT_EQ(field_value(fields, "audio.encoded_bytes"), "320");
  EXPECT_EQ(field_value(fields, "audio.aec_delay_ms"), "81");
  EXPECT_EQ(field_value(fields, "audio.last_error"), "aec_process_failed");
}

TEST(AudioDiagnosticsTest, StateJsonCarriesTelemetryFields)
{
  AudioStatus status;
  status.enabled = true;
  status.available = true;
  status.degraded = true;
  status.ptt_active = true;
  status.mic_muted = true;
  status.speaker_muted = true;
  status.volume = 0.4;
  status.device = "hw:0,0";
  status.volume_raw = 176;
  const std::string json = audio_state_json(status);
  JsonObject object;
  std::string error;
  ASSERT_TRUE(object.parse(json.data(), json.size(), error)) << error << json;
  JsonValue value;
  ASSERT_TRUE(object.get("type", value));
  EXPECT_EQ(value.text, "audio_state");
  ASSERT_TRUE(object.get("ptt_active", value));
  EXPECT_TRUE(value.boolean);
  ASSERT_TRUE(object.get("speaker_muted", value));
  EXPECT_TRUE(value.boolean);
  ASSERT_TRUE(object.get("mic_muted", value));
  EXPECT_TRUE(value.boolean);
  ASSERT_TRUE(object.get("degraded", value));
  EXPECT_TRUE(value.boolean);
  ASSERT_TRUE(object.get("volume", value));
  EXPECT_DOUBLE_EQ(value.number, 0.4);
  ASSERT_TRUE(object.get("available", value));
  EXPECT_TRUE(value.boolean);
  ASSERT_TRUE(object.get("volume_raw", value));
  EXPECT_DOUBLE_EQ(value.number, 176.0);
}

TEST(AudioDiagnosticsTest, MediaStateViewMirrorsStatus)
{
  AudioStatus status;
  status.enabled = true;
  status.available = true;
  status.degraded = true;
  status.ptt_active = true;
  status.ptt_mode = false;
  status.mic_muted = true;
  status.speaker_muted = true;
  status.volume = 0.5;
  status.device = "plughw:0,0";
  status.fallback_active = true;
  status.capture_xruns = 1;
  status.playback_xruns = 2;
  status.recoveries = 3;
  status.recover_failures = 4;
  status.reopens = 5;
  status.encoded_packets = 6;
  status.encoded_bytes = 480;
  status.decoded_packets = 7;
  status.remote_dropped = 8;
  const AudioMediaState media = audio_media_state_from_status(status);
  EXPECT_TRUE(media.enabled);
  EXPECT_TRUE(media.available);
  EXPECT_TRUE(media.degraded);
  EXPECT_TRUE(media.ptt_active);
  EXPECT_FALSE(media.ptt_mode);
  EXPECT_TRUE(media.mic_muted);
  EXPECT_TRUE(media.speaker_muted);
  EXPECT_DOUBLE_EQ(media.volume, 0.5);
  EXPECT_EQ(media.device, "plughw:0,0");
  EXPECT_TRUE(media.fallback_active);
  EXPECT_EQ(media.capture_xruns, 1u);
  EXPECT_EQ(media.playback_xruns, 2u);
  EXPECT_EQ(media.recoveries, 3u);
  EXPECT_EQ(media.recover_failures, 4u);
  EXPECT_EQ(media.reopens, 5u);
  EXPECT_EQ(media.encoded_packets, 6u);
  EXPECT_EQ(media.encoded_bytes, 480u);
  EXPECT_EQ(media.decoded_packets, 7u);
  EXPECT_EQ(media.remote_dropped, 8u);
}
}  // namespace
