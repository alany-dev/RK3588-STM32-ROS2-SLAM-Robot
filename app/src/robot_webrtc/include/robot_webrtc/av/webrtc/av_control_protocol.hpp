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

#include "robot_webrtc/av/audio/audio_types.hpp"
#include "robot_webrtc/av/webrtc/frame_meta.hpp"

namespace robot_webrtc::av
{
enum class AvControlCommandType
{
  kMediaConfig,
  kKeyframeRequest,
  kE2eReport,
  kAudioControl,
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

struct AvControlCommand
{
  AvControlCommandType type = AvControlCommandType::kUnknown;
  std::string raw_type;
  AvMediaConfigRequest media_config;
  AudioControlRequest audio_control;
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
std::string control_error_json(
  const std::string & error, const std::string & message = std::string());
}  // namespace robot_webrtc::av
