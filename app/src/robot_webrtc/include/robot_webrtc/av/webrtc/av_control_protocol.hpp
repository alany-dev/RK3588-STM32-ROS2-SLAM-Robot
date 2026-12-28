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
#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "robot_webrtc/av/audio/audio_types.hpp"
#include "robot_webrtc/av/webrtc/frame_meta.hpp"
#include "robot_webrtc/av/webrtc/media_stats.hpp"

namespace robot_webrtc::av
{
// Upper bound of browser e2e latency samples packed into one 1 Hz report.
// 512 covers several seconds at 240 fps so no displayed frame is dropped
// before the server's rolling window sees it.
constexpr size_t kMaxE2eSamplesPerReport = 512;

enum class AvControlCommandType
{
  kMediaConfig,
  kKeyframeRequest,
  kE2eReport,
  kAudioControl,
  kPing,
  kUnknown,
};

struct AvMediaConfigRequest
{
  bool has_width = false;
  int width = 0;
  bool has_height = false;
  int height = 0;
  bool has_fps = false;
  int fps = 0;
  bool has_bitrate = false;
  int bitrate_bps = 0;
};

// Optional browser audio observations inside e2e_report.audio:
// robot microphone capture -> browser playout.
struct AvAudioE2eReport
{
  bool valid = false;
  double e2e_ms = 0.0;
  double jitter_buffer_ms = 0.0;
  double decode_ms = 0.0;
  double playout_ms = 0.0;
  double fps = 0.0;
  uint64_t packets_received = 0;
  uint64_t packets_lost = 0;
};

// One browser e2e_report. packetLoss is a 0..1 fraction (the benchmark
// viewer's unit); the adaptive controller converts it to percent.
struct AvE2eReport
{
  bool has_timestamp = false;
  std::string timestamp;
  double jitter_buffer_ms = 0.0;
  double decode_ms = 0.0;
  double video_buffer_ms = 0.0;
  double total_playback_ms = 0.0;
  double rtt_ms = 0.0;
  double packet_loss = 0.0;
  double fps = 0.0;
  uint64_t frames_decoded = 0;
  uint64_t frames_dropped = 0;
  uint64_t report_count = 0;
  bool has_clock_offset = false;
  double clock_offset_ms = 0.0;
  bool has_clock_uncertainty = false;
  double clock_offset_uncertainty_ms = 0.0;
  uint64_t clock_offset_samples = 0;
  // Optional browser-side capture SOF -> expectedDisplayTime observations.
  // e2eMs is latest-value metadata; only e2eSamples is a batch of new
  // observations collected since the previous 1 Hz report (at most
  // kMaxE2eSamplesPerReport, newest last).
  bool has_e2e_ms = false;
  double e2e_ms = 0.0;
  std::vector<double> e2e_samples_ms;
  AvAudioE2eReport audio;
};

struct AvControlCommand
{
  AvControlCommandType type = AvControlCommandType::kUnknown;
  std::string raw_type;
  AvMediaConfigRequest media_config;
  AudioControlRequest audio_control;
  AvE2eReport e2e;
  // av-control ping t0 in browser performance.now() milliseconds.
  double ping_t0_ms = 0.0;
};

struct AvMediaConfig
{
  int width = 0;
  int height = 0;
  int fps = 30;
  int bitrate_bps = 4'000'000;
};

struct AvMediaState
{
  std::string encoder;
  int width = 0;
  int height = 0;
  int fps = 30;
  int bitrate_bps = 0;
  int gop_frames = 0;
  size_t viewers = 0;
  size_t max_viewers = 0;
  bool encoding = false;
  // Weak-network ladder level (0 = full baseline); -1 before the controller
  // has a baseline.
  int quality_level = -1;
  AudioMediaState audio;
};

// Parses one browser av-control JSON message.  Malformed payloads return false
// with a reason; unknown types return true with AvControlCommandType::kUnknown
// so the caller can answer with an explicit protocol error.
bool parse_av_control_command(
  const std::string & payload, AvControlCommand & out, std::string & error);

// Resolves a partial media_config request against the current configuration
// and enforces the encoder's accepted ranges (even geometry, 1-60 fps,
// 100 kbps-100 Mbps).
bool resolve_media_config(
  const AvMediaConfigRequest & request, const AvMediaConfig & current,
  AvMediaConfig & out, std::string & error);

std::string frame_meta_json(const FrameMetaRecord & record);
std::string media_state_json(const AvMediaState & state);
std::string media_config_ack_json(
  bool ok, const AvMediaState & state, const std::string & error);
std::string audio_control_ack_json(
  bool ok, const AudioMediaState & state, const std::string & error = std::string());
std::string keyframe_ack_json(bool ok, const std::string & reason = std::string());
std::string pong_json(double t0_ms, double t1_ms);
std::string quality_level_json(
  int level, const AdaptiveVideoParams & params, const std::string & reason);
std::string media_stats_json(
  const MediaStatsSnapshot & snapshot, uint64_t sequence);
std::string control_error_json(
  const std::string & error, const std::string & message = std::string());
}  // namespace robot_webrtc::av
