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
#include <memory>
#include <string>
#include <vector>

#include "robot_webrtc/av/audio/audio_config.hpp"

namespace robot_webrtc::av
{
// One mono Opus encoder/decoder pair. Only the pipeline's audio thread uses
// it; Opus headers stay inside the .cpp.
class AudioCodec
{
public:
  virtual ~AudioCodec() = default;
  virtual const char * name() const = 0;
  // Encodes `frame_samples` mono int16 samples at config.sample_rate into one
  // packet. Returns the packet size (> 0) or a negative Opus error.
  virtual int encode(
    const int16_t * pcm, int frame_samples,
    std::vector<uint8_t> & packet) = 0;
  // Decodes one packet into mono PCM. data == nullptr with size 0 asks for
  // packet-loss concealment; fec requests in-band forward error correction.
  virtual int decode(
    const uint8_t * data, size_t size, int16_t * pcm, int max_samples,
    bool fec = false) = 0;
};

// Returns nullptr and an error string when Opus is not available in this
// build or encoder/decoder initialization fails.
std::unique_ptr<AudioCodec> create_opus_audio_codec(
  const AudioConfig & config, std::string & error);
}  // namespace robot_webrtc::av
