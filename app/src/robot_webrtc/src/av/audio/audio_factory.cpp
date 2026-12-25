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
#include "robot_webrtc/av/audio/audio_pipeline.hpp"

namespace robot_webrtc::av
{
AudioPipelineDependencies board_audio_dependencies()
{
  AudioPipelineDependencies deps;
  deps.create_io = []() {return create_alsa_audio_io();};
  deps.create_codec = [](
    const AudioConfig & config, std::string & error) {
      return create_opus_audio_codec(config, error);
    };
  deps.create_aec = [](
    const AudioConfig & config, std::string & error) {
      return create_webrtc_echo_canceller(config, error);
    };
  return deps;
}
}  // namespace robot_webrtc::av
