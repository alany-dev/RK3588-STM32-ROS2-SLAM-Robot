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

namespace robot_webrtc::av
{
// Pure audio policy shared by the pipeline and its unit tests. No ALSA, Opus
// or WebRTC dependencies so the behavior is testable on any dev host.

// Maps a linear-amplitude UI percentage to the ES8388 'PCM' raw control
// (0..192, 0.5 dB per step, 0 dB at the maximum): 40% -> raw 176 (-8 dB).
// Mapping the percentage linearly onto the raw range would land at -57 dB
// and is inaudible on this codec.
int volume_percent_to_raw(
  int percent, int raw_min, int raw_max, double db_step);

// Half-duplex fallback: when AEC is unavailable the robot microphone is muted
// while the speaker path is active. PTT gates browser audio independently.
struct AudioDegradeState
{
  bool aec_available = true;
  bool playback_active = false;

  bool degraded() const {return !aec_available;}
  bool mic_muted() const {return !aec_available && playback_active;}
};

// Browser -> robot direction: PTT mode only plays remote audio while the
// operator holds push-to-talk; full-duplex mode plays it unconditionally and
// speaker mute always wins. Robot -> browser is not gated by PTT.
struct AudioPttPolicy
{
  bool ptt_mode = true;
  bool ptt_active = false;
  bool speaker_muted = false;

  bool browser_audio_allowed() const
  {
    return !speaker_muted && (!ptt_mode || ptt_active);
  }
};
}  // namespace robot_webrtc::av
