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
#include <cstdint>
#include <string>
#include <vector>

namespace robot_webrtc::av
{
// Encoded mono Opus access unit produced by the audio pipeline. Ticket 12
// drains these onto the AV WebRTC audio track.
struct EncodedAudioPacket
{
  std::vector<uint8_t> data;
  int64_t capture_ts_mono_ns = 0;
  // CLOCK_MONOTONIC time the Opus encode finished (0 when unknown).
  int64_t encoded_ts_mono_ns = 0;
  uint64_t sequence = 0;
  int sample_rate = 48000;
  int sample_count = 0;
};

// Snapshot used by /diagnostics (audio.*), /robot_webrtc/audio_state and the
// AV media_state JSON.
struct AudioStatus
{
  bool enabled = false;
  bool available = false;
  bool open = false;
  bool running = false;
  bool degraded = false;
  bool aec_enabled = true;
  bool aec_available = false;
  std::string aec_error;
  std::string device_requested;
  std::string device;
  bool fallback_active = false;
  std::string mixer_device;
  bool mixer_available = false;
  std::string mixer_error;
  bool ptt_mode = true;
  bool ptt_active = false;
  // Effective state: requested mute or the half-duplex AEC fallback gate.
  bool mic_muted = false;
  bool mic_mute_requested = false;
  bool speaker_muted = false;
  bool playback_active = false;
  double volume = 1.0;
  int volume_raw = 0;
  int capture_gain_raw = 0;
  int aec_delay_ms = 81;
  int sample_rate = 48000;
  int channels = 2;
  int period_frames = 960;
  int period_ms = 20;
  int periods = 4;
  int buffer_ms = 80;
  uint64_t periods_processed = 0;
  uint64_t capture_blocks = 0;
  uint64_t playback_blocks = 0;
  uint64_t playback_remote_blocks = 0;
  uint64_t playback_silence_blocks = 0;
  uint64_t encoded_packets = 0;
  uint64_t encoded_bytes = 0;
  uint64_t encoded_packets_in_queue = 0;
  uint64_t encoded_dropped = 0;
  uint64_t encode_errors = 0;
  uint64_t decoded_packets = 0;
  uint64_t decode_errors = 0;
  uint64_t remote_dropped = 0;
  uint64_t remote_packets_in_queue = 0;
  uint64_t capture_xruns = 0;
  uint64_t playback_xruns = 0;
  int last_capture_xrun_code = 0;
  int last_playback_xrun_code = 0;
  uint64_t recoveries = 0;
  uint64_t recover_failures = 0;
  uint64_t reopens = 0;
  uint64_t reopen_failures = 0;
  uint64_t io_errors = 0;
  uint64_t capture_timeouts = 0;
  uint64_t playback_timeouts = 0;
  uint64_t mic_muted_blocks = 0;
  uint64_t aec_blocks = 0;
  uint64_t aec_errors = 0;
  uint64_t aec_disabled_events = 0;
  std::string last_error;
};

// Compact audio view carried in AvMediaState / av-control media_state and
// audio_control_ack. Counters are cumulative since the pipeline started.
struct AudioMediaState
{
  bool enabled = false;
  bool available = false;
  bool degraded = false;
  bool aec_available = false;
  bool ptt_mode = true;
  bool ptt_active = false;
  bool mic_muted = false;
  bool speaker_muted = false;
  double volume = 1.0;
  std::string device;
  bool fallback_active = false;
  uint64_t periods_processed = 0;
  uint64_t capture_xruns = 0;
  uint64_t playback_xruns = 0;
  uint64_t recoveries = 0;
  uint64_t recover_failures = 0;
  uint64_t reopens = 0;
  uint64_t encoded_packets = 0;
  uint64_t encoded_bytes = 0;
  uint64_t decoded_packets = 0;
  uint64_t remote_dropped = 0;
  uint64_t mic_muted_blocks = 0;
};

inline bool operator==(const AudioMediaState & a, const AudioMediaState & b)
{
  return a.enabled == b.enabled && a.available == b.available &&
         a.degraded == b.degraded && a.aec_available == b.aec_available &&
         a.ptt_mode == b.ptt_mode && a.ptt_active == b.ptt_active &&
         a.mic_muted == b.mic_muted &&
         a.speaker_muted == b.speaker_muted && a.volume == b.volume &&
         a.device == b.device && a.fallback_active == b.fallback_active &&
         a.periods_processed == b.periods_processed &&
         a.capture_xruns == b.capture_xruns &&
         a.playback_xruns == b.playback_xruns &&
         a.recoveries == b.recoveries &&
         a.recover_failures == b.recover_failures && a.reopens == b.reopens &&
         a.encoded_packets == b.encoded_packets &&
         a.encoded_bytes == b.encoded_bytes &&
         a.decoded_packets == b.decoded_packets &&
         a.remote_dropped == b.remote_dropped &&
         a.mic_muted_blocks == b.mic_muted_blocks;
}

inline bool operator!=(const AudioMediaState & a, const AudioMediaState & b)
{
  return !(a == b);
}

// True when the discrete audio state carried in media_state changed. Counters
// are deliberately excluded so media_state is not broadcast every period.
bool audio_media_state_changed(
  const AudioMediaState & before, const AudioMediaState & after);

// Browser audio_control request. Only fields present in the JSON are applied.
struct AudioControlRequest
{
  bool has_ptt_active = false;
  bool ptt_active = false;
  bool has_ptt_mode = false;
  bool ptt_mode = true;
  bool has_mic_muted = false;
  bool mic_muted = false;
  bool has_speaker_muted = false;
  bool speaker_muted = false;
  bool has_volume = false;
  double volume = 1.0;
};

// Seam between the AV WebRTC bridge and the audio pipeline. The pipeline
// implements it; tests inject a fake to check protocol and role gating.
class AudioControlPort
{
public:
  virtual ~AudioControlPort() = default;
  virtual AudioMediaState audio_media_state() const = 0;
  virtual bool apply_audio_control(
    const AudioControlRequest & request, std::string & error) = 0;
  // Safety: a disconnected PTT holder must not leave push-to-talk latched.
  virtual void release_ptt() = 0;
};

// Encoded packet seam between the audio pipeline and the AV WebRTC session:
// robot -> browser Opus packets are drained with take_encoded_packet, browser
// -> robot Opus payloads are queued with push_remote_packet.
class AudioPacketPort
{
public:
  virtual ~AudioPacketPort() = default;
  virtual bool take_encoded_packet(EncodedAudioPacket & out) = 0;
  virtual void push_remote_packet(const uint8_t * data, size_t size) = 0;
};
}  // namespace robot_webrtc::av
