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

#include <string>
#include <vector>

#include "robot_webrtc/av/audio/audio_types.hpp"

namespace robot_webrtc::av
{
struct AudioDiagnosticField
{
  std::string key;
  std::string value;
};

// ROS-free /diagnostics key/value construction for the AV audio pipeline.
// audio.available, audio.ptt_active, audio.speaker_muted, audio.mic_muted,
// audio.degraded and audio.volume are consumed by the Data telemetry node.
std::vector<AudioDiagnosticField> audio_diagnostics_fields(
  const AudioStatus & status);

// /robot_webrtc/audio_state payload: ptt_active, speaker_muted, mic_muted,
// volume and degraded are the telemetry contract; the remaining fields are
// diagnostic detail ignored by older consumers.
std::string audio_state_json(const AudioStatus & status);

AudioMediaState audio_media_state_from_status(const AudioStatus & status);
}  // namespace robot_webrtc::av
