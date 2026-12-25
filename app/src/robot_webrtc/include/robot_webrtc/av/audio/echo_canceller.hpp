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

#include <cstdint>
#include <memory>
#include <string>

#include "robot_webrtc/av/audio/audio_config.hpp"

namespace robot_webrtc::av
{
// Board-side AEC/NS/AGC (WebRTC audio processing). Only the pipeline's audio
// thread uses it; WebRTC headers stay inside the .cpp.
class EchoCanceller
{
public:
  virtual ~EchoCanceller() = default;
  virtual const char * name() const = 0;
  // Processes one 10 ms frame of near-end (mono capture) against the far-end
  // reference (mono playback on the same timeline as written to ALSA).
  // `near`, `far` and `out` hold `frames` samples (480 at 48 kHz).
  virtual bool process(
    const int16_t * near, const int16_t * far, int frames, int16_t * out) = 0;
};

// Returns nullptr and an error string when the WebRTC audio processing stack
// is not available or initialization fails; callers fall back to half-duplex.
std::unique_ptr<EchoCanceller> create_webrtc_echo_canceller(
  const AudioConfig & config, std::string & error);
}  // namespace robot_webrtc::av
