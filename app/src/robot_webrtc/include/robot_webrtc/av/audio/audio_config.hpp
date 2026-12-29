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
#pragma once

#include <cstddef>
#include <string>
#include <vector>

#include "robot_webrtc/common/fallback/degradation.hpp"

namespace robot_webrtc::av
{
// Single source of defaults for the AV audio pipeline. The node's
// declare_parameter calls start from these values and the compatibility YAML
// only overrides them: do not repeat defaults in the node or in YAML.
// Values come from the ticket 03 board benchmark on the ES8388 codec
// (tools/webrtc/audio/README.md).
struct AudioConfig
{
  bool enabled = true;
  // Direct ALSA, never "default" (PulseAudio). hw:0,0 only accepts stereo
  // S16_LE at 48 kHz; plughw:0,0 converts when the hardware device fails.
  std::string device = "hw:0,0";
  std::string fallback_device = "plughw:0,0";
  std::string mixer_device = "hw:0";
  int sample_rate = 48000;
  // Hardware rejects mono; open stereo and downmix to mono in software.
  int channels = 2;
  // 20 ms period / 80 ms buffer (4 periods) from the board benchmark.
  int period_frames = 960;
  int periods = 4;
  // Playback is prefilled with 4 periods of silence before capture starts,
  // otherwise playback underruns periodically.
  int prefill_periods = 4;
  // Half-duplex fallback keeps the microphone muted until the speaker buffer
  // has drained after the last remote audio period.
  int half_duplex_hangover_periods = 5;
  // ALSA simple-control names (not the raw kcontrol names).
  std::string volume_control = "PCM";
  std::string capture_mute_control = "Capture Mute";
  std::string capture_mute_fallback_control = "Capture Digital";
  std::string capture_gain_left_control = "Left Channel";
  std::string capture_gain_right_control = "Right Channel";
  // ES8388 'PCM' is 0..192 at 0.5 dB per step (0 dB at 192).
  int volume_raw_min = 0;
  int volume_raw_max = 192;
  double volume_db_step = 0.5;
  int volume_percent = 100;
  int capture_gain_raw = 3;
  bool apply_capture_gain = true;
  // Browser -> robot defaults to push-to-talk; robot -> browser is on.
  bool ptt_mode = true;
  // WebRTC APM (AEC/NS/AGC). Delay is the measured write -> capture loopback
  // delay in ms; DelayAgnostic tracks the residual.
  bool aec_enabled = true;
  int aec_delay_ms = 81;
  int aec_failure_threshold = 3;
  // Opus 20 ms / 32 kbps / mono / complexity 5 / FEC on / DTX off.
  int opus_bitrate_bps = 32000;
  int opus_complexity = 5;
  bool opus_fec = true;
  bool opus_dtx = false;
  int opus_packet_loss_percent = 10;
  size_t remote_queue_packets = 10;
  size_t encoded_queue_packets = 50;
  size_t max_packet_bytes = 4000;
  // Consecutive recovery/open failures before closing and reopening the PCM.
  int max_consecutive_failures = 3;
  int reopen_backoff_ms = 1000;
  // Ticket 22: probe the primary hw device while on plughw fallback every
  // 30 s with exponential backoff (30 -> 60 -> ... -> 300 s), requiring two
  // healthy windows 1 s apart; manual hold pauses automatic probes.
  common::FallbackConfig recovery;
  // ROS topic on which the AV node publishes audio state JSON for telemetry.
  std::string state_topic = "/robot_webrtc/audio_state";
};

struct AudioConfigValidation
{
  AudioConfig config;
  std::vector<std::string> warnings;
};

// Range-checks tuning values and falls back to AudioConfig defaults for
// invalid ones; each fallback is reported in warnings for the startup log.
AudioConfigValidation validate_audio_config(const AudioConfig & raw);

// 20 ms for the default 960 frames at 48 kHz, 80 ms for 4 periods.
int audio_period_ms(const AudioConfig & config);
int audio_buffer_ms(const AudioConfig & config);
}  // namespace robot_webrtc::av
