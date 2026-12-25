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
enum class AudioIoResult
{
  kOk,
  kTimeout,
  // XRUN (playback underrun / capture overrun) or a suspended stream.
  kXrun,
  kError,
};

struct AudioIoTransfer
{
  AudioIoResult result = AudioIoResult::kOk;
  int frames = 0;
  int error_code = 0;
  std::string error;
};

// ALSA seam for the full-duplex duplex path. One instance owns one capture
// PCM, one playback PCM and the mixer handle; the pipeline serializes access.
class AudioIo
{
public:
  virtual ~AudioIo() = default;
  // Opens capture and playback on `device` and applies the PCM hw params.
  virtual bool open(
    const AudioConfig & config, const std::string & device,
    std::string & error) = 0;
  virtual void close() = 0;
  virtual bool is_open() const = 0;
  virtual const std::string & device() const = 0;
  // Reads/writes exactly `frames` interleaved stereo S16_LE frames.
  virtual AudioIoTransfer read_capture(int16_t * interleaved, int frames) = 0;
  virtual AudioIoTransfer write_playback(
    const int16_t * interleaved, int frames) = 0;
  // snd_pcm_recover on the failed direction; false when it did not recover.
  virtual bool recover(
    bool capture, int error_code, std::string & error) = 0;
  // Writes `periods` periods of silence into playback (writei starts it).
  virtual bool prefill_playback(
    int frames, int periods, std::string & error) = 0;
  // snd_pcm_start on capture after open or a capture xrun recovery.
  virtual bool start_capture(std::string & error) = 0;
  // Starts playback if it is not already running (best effort after prefill).
  virtual bool start_playback(std::string & error) = 0;
  // Mixer controls; false when the control is unavailable on this card.
  virtual bool mixer_available() const = 0;
  virtual const std::string & mixer_error() const = 0;
  virtual bool set_volume_raw(int raw, std::string & error) = 0;
  virtual bool set_capture_mute(bool muted, std::string & error) = 0;
  virtual bool set_capture_gain(int raw, std::string & error) = 0;
};

// Returns nullptr when ALSA support was not compiled into this build.
std::unique_ptr<AudioIo> create_alsa_audio_io();
}  // namespace robot_webrtc::av
