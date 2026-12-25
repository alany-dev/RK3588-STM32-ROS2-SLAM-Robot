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
#include "robot_webrtc/av/audio/audio_diagnostics.hpp"

#include <cmath>
#include <iomanip>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include "robot_webrtc/common/json/json_object.hpp"

namespace robot_webrtc::av
{
namespace
{
using common::JsonBuilder;

std::string bool_text(bool value)
{
  return value ? "true" : "false";
}

std::string number_text(double value)
{
  if (!std::isfinite(value)) {
    return "0";
  }
  std::ostringstream out;
  out << std::setprecision(9) << value;
  return out.str();
}

void add(
  std::vector<AudioDiagnosticField> & fields, const std::string & key,
  const std::string & value)
{
  fields.push_back(AudioDiagnosticField{key, value});
}
}  // namespace

std::vector<AudioDiagnosticField> audio_diagnostics_fields(
  const AudioStatus & status)
{
  std::vector<AudioDiagnosticField> fields;
  add(fields, "audio.enabled", bool_text(status.enabled));
  add(fields, "audio.available", bool_text(status.available));
  add(fields, "audio.open", bool_text(status.open));
  add(fields, "audio.running", bool_text(status.running));
  add(fields, "audio.degraded", bool_text(status.degraded));
  add(fields, "audio.aec_enabled", bool_text(status.aec_enabled));
  add(fields, "audio.aec_available", bool_text(status.aec_available));
  if (!status.aec_error.empty()) {
    add(fields, "audio.aec_error", status.aec_error);
  }
  add(fields, "audio.device_requested", status.device_requested);
  add(fields, "audio.device", status.device);
  add(fields, "audio.fallback_active", bool_text(status.fallback_active));
  add(fields, "audio.mixer_device", status.mixer_device);
  add(fields, "audio.mixer_available", bool_text(status.mixer_available));
  if (!status.mixer_error.empty()) {
    add(fields, "audio.mixer_error", status.mixer_error);
  }
  add(fields, "audio.ptt_mode", bool_text(status.ptt_mode));
  add(fields, "audio.ptt_active", bool_text(status.ptt_active));
  add(fields, "audio.mic_muted", bool_text(status.mic_muted));
  add(
    fields, "audio.mic_mute_requested",
    bool_text(status.mic_mute_requested));
  add(fields, "audio.speaker_muted", bool_text(status.speaker_muted));
  add(fields, "audio.playback_active", bool_text(status.playback_active));
  add(fields, "audio.volume", number_text(status.volume));
  add(fields, "audio.volume_raw", std::to_string(status.volume_raw));
  add(fields, "audio.capture_gain_raw", std::to_string(status.capture_gain_raw));
  add(fields, "audio.aec_delay_ms", std::to_string(status.aec_delay_ms));
  add(fields, "audio.sample_rate", std::to_string(status.sample_rate));
  add(fields, "audio.channels", std::to_string(status.channels));
  add(fields, "audio.period_frames", std::to_string(status.period_frames));
  add(fields, "audio.period_ms", std::to_string(status.period_ms));
  add(fields, "audio.periods", std::to_string(status.periods));
  add(fields, "audio.buffer_ms", std::to_string(status.buffer_ms));
  add(
    fields, "audio.periods_processed",
    std::to_string(status.periods_processed));
  add(fields, "audio.capture_blocks", std::to_string(status.capture_blocks));
  add(fields, "audio.playback_blocks", std::to_string(status.playback_blocks));
  add(
    fields, "audio.playback_remote_blocks",
    std::to_string(status.playback_remote_blocks));
  add(
    fields, "audio.playback_silence_blocks",
    std::to_string(status.playback_silence_blocks));
  add(fields, "audio.encoded_packets", std::to_string(status.encoded_packets));
  add(fields, "audio.encoded_bytes", std::to_string(status.encoded_bytes));
  add(
    fields, "audio.encoded_packets_in_queue",
    std::to_string(status.encoded_packets_in_queue));
  add(fields, "audio.encoded_dropped", std::to_string(status.encoded_dropped));
  add(fields, "audio.encode_errors", std::to_string(status.encode_errors));
  add(fields, "audio.decoded_packets", std::to_string(status.decoded_packets));
  add(fields, "audio.decode_errors", std::to_string(status.decode_errors));
  add(fields, "audio.remote_dropped", std::to_string(status.remote_dropped));
  add(
    fields, "audio.remote_packets_in_queue",
    std::to_string(status.remote_packets_in_queue));
  add(fields, "audio.capture_xruns", std::to_string(status.capture_xruns));
  add(fields, "audio.playback_xruns", std::to_string(status.playback_xruns));
  if (status.capture_xruns > 0) {
    add(
      fields, "audio.last_capture_xrun_code",
      std::to_string(status.last_capture_xrun_code));
  }
  if (status.playback_xruns > 0) {
    add(
      fields, "audio.last_playback_xrun_code",
      std::to_string(status.last_playback_xrun_code));
  }
  add(fields, "audio.recoveries", std::to_string(status.recoveries));
  add(
    fields, "audio.recover_failures",
    std::to_string(status.recover_failures));
  add(fields, "audio.reopens", std::to_string(status.reopens));
  add(
    fields, "audio.reopen_failures",
    std::to_string(status.reopen_failures));
  add(fields, "audio.io_errors", std::to_string(status.io_errors));
  add(
    fields, "audio.capture_timeouts",
    std::to_string(status.capture_timeouts));
  add(
    fields, "audio.playback_timeouts",
    std::to_string(status.playback_timeouts));
  add(
    fields, "audio.mic_muted_blocks",
    std::to_string(status.mic_muted_blocks));
  add(fields, "audio.aec_blocks", std::to_string(status.aec_blocks));
  add(fields, "audio.aec_errors", std::to_string(status.aec_errors));
  add(
    fields, "audio.aec_disabled_events",
    std::to_string(status.aec_disabled_events));
  if (!status.last_error.empty()) {
    add(fields, "audio.last_error", status.last_error);
  }
  return fields;
}

std::string audio_state_json(const AudioStatus & status)
{
  // Keep this payload small enough for the Data node's JsonObject parser
  // (32 fields); full counters live in /diagnostics audio.* and media_state.
  JsonBuilder builder;
  builder.string("type", "audio_state");
  builder.boolean("enabled", status.enabled);
  builder.boolean("available", status.available);
  builder.boolean("degraded", status.degraded);
  builder.boolean("aec_available", status.aec_available);
  builder.boolean("ptt_mode", status.ptt_mode);
  builder.boolean("ptt_active", status.ptt_active);
  builder.boolean("mic_muted", status.mic_muted);
  builder.boolean("mic_mute_requested", status.mic_mute_requested);
  builder.boolean("speaker_muted", status.speaker_muted);
  builder.boolean("playback_active", status.playback_active);
  builder.number("volume", status.volume);
  builder.integer("volume_raw", status.volume_raw);
  builder.string("device", status.device);
  builder.boolean("fallback_active", status.fallback_active);
  builder.integer("capture_xruns", static_cast<int64_t>(status.capture_xruns));
  builder.integer("playback_xruns", static_cast<int64_t>(status.playback_xruns));
  builder.integer("recoveries", static_cast<int64_t>(status.recoveries));
  builder.integer("reopens", static_cast<int64_t>(status.reopens));
  builder.integer("encoded_packets", static_cast<int64_t>(status.encoded_packets));
  builder.integer("encoded_bytes", static_cast<int64_t>(status.encoded_bytes));
  builder.integer("remote_dropped", static_cast<int64_t>(status.remote_dropped));
  if (!status.last_error.empty()) {
    builder.string("last_error", status.last_error);
  }
  return builder.str();
}

bool audio_media_state_changed(
  const AudioMediaState & before, const AudioMediaState & after)
{
  return before.enabled != after.enabled ||
         before.available != after.available ||
         before.degraded != after.degraded ||
         before.aec_available != after.aec_available ||
         before.ptt_mode != after.ptt_mode ||
         before.ptt_active != after.ptt_active ||
         before.mic_muted != after.mic_muted ||
         before.speaker_muted != after.speaker_muted ||
         before.volume != after.volume ||
         before.device != after.device ||
         before.fallback_active != after.fallback_active;
}

AudioMediaState audio_media_state_from_status(const AudioStatus & status)
{
  AudioMediaState state;
  state.enabled = status.enabled;
  state.available = status.available;
  state.degraded = status.degraded;
  state.aec_available = status.aec_available;
  state.ptt_mode = status.ptt_mode;
  state.ptt_active = status.ptt_active;
  state.mic_muted = status.mic_muted;
  state.speaker_muted = status.speaker_muted;
  state.volume = status.volume;
  state.device = status.device;
  state.fallback_active = status.fallback_active;
  state.periods_processed = status.periods_processed;
  state.capture_xruns = status.capture_xruns;
  state.playback_xruns = status.playback_xruns;
  state.recoveries = status.recoveries;
  state.recover_failures = status.recover_failures;
  state.reopens = status.reopens;
  state.encoded_packets = status.encoded_packets;
  state.encoded_bytes = status.encoded_bytes;
  state.decoded_packets = status.decoded_packets;
  state.remote_dropped = status.remote_dropped;
  state.mic_muted_blocks = status.mic_muted_blocks;
  return state;
}
}  // namespace robot_webrtc::av
