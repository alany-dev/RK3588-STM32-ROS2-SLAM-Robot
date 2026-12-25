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
#include "robot_webrtc/av/audio/audio_io.hpp"

#include <algorithm>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "robot_webrtc/features.hpp"

#if ROBOT_WEBRTC_HAVE_ALSA
#include <alsa/asoundlib.h>

namespace robot_webrtc::av
{
namespace
{
constexpr int kIoTimeoutMs = 200;

std::string alsa_error(int code)
{
  const char * text = snd_strerror(code);
  return text == nullptr ?
         ("alsa_error_" + std::to_string(code)) : std::string(text);
}

snd_mixer_elem_t * find_simple_elem(
  snd_mixer_t * mixer, const std::string & name)
{
  if (mixer == nullptr) {
    return nullptr;
  }
  for (snd_mixer_elem_t * elem = snd_mixer_first_elem(mixer);
    elem != nullptr; elem = snd_mixer_elem_next(elem))
  {
    if (snd_mixer_elem_get_type(elem) != SND_MIXER_ELEM_SIMPLE) {
      continue;
    }
    const char * elem_name = snd_mixer_selem_get_name(elem);
    if (elem_name != nullptr && name == elem_name) {
      return elem;
    }
  }
  return nullptr;
}

snd_pcm_t * open_pcm(
  const AudioConfig & config, const std::string & device,
  snd_pcm_stream_t stream, std::string & error)
{
  const char * name = stream == SND_PCM_STREAM_CAPTURE ? "capture" : "playback";
  snd_pcm_t * pcm = nullptr;
  int rc = snd_pcm_open(&pcm, device.c_str(), stream, SND_PCM_NONBLOCK);
  if (rc < 0) {
    error = device + " " + name + " open: " + alsa_error(rc);
    return nullptr;
  }
  snd_pcm_hw_params_t * hw = nullptr;
  auto fail = [&](const char * what) -> snd_pcm_t * {
      error = device + " " + name + " " + what + ": " + alsa_error(rc);
      if (hw != nullptr) {
        snd_pcm_hw_params_free(hw);
      }
      snd_pcm_close(pcm);
      return nullptr;
    };
  rc = snd_pcm_hw_params_malloc(&hw);
  if (rc < 0) {
    hw = nullptr;
    return fail("hw_params_malloc");
  }
  if ((rc = snd_pcm_hw_params_any(pcm, hw)) < 0) {
    return fail("hw_params_any");
  }
  if ((rc = snd_pcm_hw_params_set_access(
      pcm, hw, SND_PCM_ACCESS_RW_INTERLEAVED)) < 0)
  {
    return fail("set_access");
  }
  if ((rc = snd_pcm_hw_params_set_format(
      pcm, hw, SND_PCM_FORMAT_S16_LE)) < 0)
  {
    return fail("set_format");
  }
  if ((rc = snd_pcm_hw_params_set_channels(
      pcm, hw, static_cast<unsigned int>(config.channels))) < 0)
  {
    return fail("set_channels");
  }
  unsigned int rate = static_cast<unsigned int>(config.sample_rate);
  if ((rc = snd_pcm_hw_params_set_rate(pcm, hw, rate, 0)) < 0) {
    return fail("set_rate");
  }
  snd_pcm_uframes_t period = static_cast<snd_pcm_uframes_t>(config.period_frames);
  if ((rc = snd_pcm_hw_params_set_period_size(pcm, hw, period, 0)) < 0) {
    int dir = 0;
    period = static_cast<snd_pcm_uframes_t>(config.period_frames);
    if ((rc = snd_pcm_hw_params_set_period_size_near(
        pcm, hw, &period, &dir)) < 0)
    {
      return fail("set_period_size");
    }
  }
  snd_pcm_uframes_t buffer = static_cast<snd_pcm_uframes_t>(
    config.period_frames) * static_cast<snd_pcm_uframes_t>(config.periods);
  if ((rc = snd_pcm_hw_params_set_buffer_size(pcm, hw, buffer)) < 0) {
    buffer = static_cast<snd_pcm_uframes_t>(config.period_frames) *
      static_cast<snd_pcm_uframes_t>(config.periods);
    if ((rc = snd_pcm_hw_params_set_buffer_size_near(
        pcm, hw, &buffer)) < 0)
    {
      return fail("set_buffer_size");
    }
  }
  if ((rc = snd_pcm_hw_params(pcm, hw)) < 0) {
    return fail("set_hw_params");
  }
  snd_pcm_uframes_t actual_period = 0;
  snd_pcm_uframes_t actual_buffer = 0;
  int dir = 0;
  snd_pcm_hw_params_get_period_size(hw, &actual_period, &dir);
  snd_pcm_hw_params_get_buffer_size(hw, &actual_buffer);
  snd_pcm_hw_params_free(hw);
  hw = nullptr;
  if (actual_period != static_cast<snd_pcm_uframes_t>(config.period_frames)) {
    error = device + " " + name + " period size " +
      std::to_string(actual_period) + " != " +
      std::to_string(config.period_frames);
    snd_pcm_close(pcm);
    return nullptr;
  }
  if (actual_buffer < static_cast<snd_pcm_uframes_t>(config.period_frames)) {
    error = device + " " + name + " buffer size too small";
    snd_pcm_close(pcm);
    return nullptr;
  }
  if ((rc = snd_pcm_prepare(pcm)) < 0) {
    error = device + " " + name + " prepare: " + alsa_error(rc);
    snd_pcm_close(pcm);
    return nullptr;
  }
  return pcm;
}

class AlsaAudioIo : public AudioIo
{
public:
  ~AlsaAudioIo() override {close();}

  bool open(
    const AudioConfig & config, const std::string & device,
    std::string & error) override
  {
    close();
    config_ = config;
    device_ = device;
    capture_ = open_pcm(config_, device_, SND_PCM_STREAM_CAPTURE, error);
    if (capture_ == nullptr) {
      return false;
    }
    playback_ = open_pcm(config_, device_, SND_PCM_STREAM_PLAYBACK, error);
    if (playback_ == nullptr) {
      close();
      return false;
    }
    open_mixer();
    return true;
  }

  void close() override
  {
    if (capture_ != nullptr) {
      snd_pcm_drop(capture_);
      snd_pcm_close(capture_);
      capture_ = nullptr;
    }
    if (playback_ != nullptr) {
      snd_pcm_drop(playback_);
      snd_pcm_close(playback_);
      playback_ = nullptr;
    }
    if (mixer_ != nullptr) {
      snd_mixer_close(mixer_);
      mixer_ = nullptr;
    }
    volume_elem_ = nullptr;
    capture_mute_elem_ = nullptr;
    capture_mute_volume_elem_ = nullptr;
    gain_left_elem_ = nullptr;
    gain_right_elem_ = nullptr;
    mixer_available_ = false;
    mixer_error_.clear();
  }

  bool is_open() const override
  {
    return capture_ != nullptr && playback_ != nullptr;
  }

  const std::string & device() const override {return device_;}

  AudioIoTransfer read_capture(
    int16_t * interleaved, int frames) override
  {
    return transfer_stream(true, interleaved, frames);
  }

  AudioIoTransfer write_playback(
    const int16_t * interleaved, int frames) override
  {
    return transfer_stream(
      false, const_cast<int16_t *>(interleaved), frames);
  }

  bool recover(
    bool capture, int error_code, std::string & error) override
  {
    snd_pcm_t * pcm = capture ? capture_ : playback_;
    if (pcm == nullptr) {
      error = "stream not open";
      return false;
    }
    const int rc = snd_pcm_recover(pcm, error_code, 1);
    if (rc < 0) {
      error = std::string(capture ? "capture" : "playback") +
        " recover: " + alsa_error(rc);
      return false;
    }
    return true;
  }

  bool prefill_playback(
    int frames, int periods, std::string & error) override
  {
    error.clear();
    if (playback_ == nullptr) {
      error = "playback stream not open";
      return false;
    }
    if (frames <= 0 || periods <= 0) {
      error = "invalid prefill size";
      return false;
    }
    std::vector<int16_t> silence(
      static_cast<size_t>(frames) * static_cast<size_t>(config_.channels), 0);
    for (int period = 0; period < periods; ++period) {
      int written = 0;
      while (written < frames) {
        const int ready = snd_pcm_wait(playback_, kIoTimeoutMs);
        if (ready < 0) {
          error = "prefill wait: " + alsa_error(ready);
          return false;
        }
        if (ready == 0) {
          error = "prefill timeout";
          return false;
        }
        const snd_pcm_sframes_t rc = snd_pcm_writei(
          playback_,
          silence.data() + static_cast<size_t>(written) *
          static_cast<size_t>(config_.channels),
          frames - written);
        if (rc < 0) {
          error = "prefill write: " + alsa_error(static_cast<int>(rc));
          return false;
        }
        if (rc == 0) {
          error = "prefill wrote zero frames";
          return false;
        }
        written += static_cast<int>(rc);
      }
    }
    return true;
  }

  bool start_capture(std::string & error) override
  {
    return start_stream(capture_, "capture", error);
  }

  bool start_playback(std::string & error) override
  {
    return start_stream(playback_, "playback", error);
  }

  bool mixer_available() const override {return mixer_available_;}

  const std::string & mixer_error() const override {return mixer_error_;}

  bool set_volume_raw(int raw, std::string & error) override
  {
    error.clear();
    if (volume_elem_ == nullptr) {
      error = "volume control unavailable";
      return false;
    }
    long minimum = 0;  // NOLINT(runtime/int)
    long maximum = 0;  // NOLINT(runtime/int)
    if (snd_mixer_selem_get_playback_volume_range(
        volume_elem_, &minimum, &maximum) < 0)
    {
      error = "volume range unavailable";
      return false;
    }
    const long value = std::clamp<long>(raw, minimum, maximum);  // NOLINT(runtime/int)
    const int rc =
      snd_mixer_selem_set_playback_volume_all(volume_elem_, value);
    if (rc < 0) {
      error = "set_playback_volume: " + alsa_error(rc);
      return false;
    }
    return true;
  }

  bool set_capture_mute(bool muted, std::string & error) override
  {
    error.clear();
    if (capture_mute_elem_ != nullptr) {
      const int rc = snd_mixer_selem_set_capture_switch_all(
        capture_mute_elem_, muted ? 0 : 1);
      if (rc < 0) {
        error = "set_capture_switch: " + alsa_error(rc);
        return false;
      }
      return true;
    }
    if (capture_mute_volume_elem_ != nullptr) {
      long minimum = 0;  // NOLINT(runtime/int)
      long maximum = 0;  // NOLINT(runtime/int)
      if (snd_mixer_selem_get_capture_volume_range(
          capture_mute_volume_elem_, &minimum, &maximum) < 0)
      {
        error = "capture volume range unavailable";
        return false;
      }
      const int rc = snd_mixer_selem_set_capture_volume_all(
        capture_mute_volume_elem_, muted ? minimum : maximum);
      if (rc < 0) {
        error = "set_capture_volume: " + alsa_error(rc);
        return false;
      }
      return true;
    }
    error = "capture mute control unavailable";
    return false;
  }

  bool set_capture_gain(int raw, std::string & error) override
  {
    error.clear();
    if (gain_left_elem_ == nullptr || gain_right_elem_ == nullptr) {
      error = "capture gain controls unavailable";
      return false;
    }
    if (!set_capture_gain_elem(gain_left_elem_, raw, error)) {
      return false;
    }
    return set_capture_gain_elem(gain_right_elem_, raw, error);
  }

private:
  AudioIoTransfer transfer_stream(
    bool capture, int16_t * interleaved, int frames)
  {
    AudioIoTransfer transfer;
    snd_pcm_t * pcm = capture ? capture_ : playback_;
    if (pcm == nullptr || interleaved == nullptr || frames <= 0) {
      transfer.result = AudioIoResult::kError;
      transfer.error = capture ? "capture stream not open" :
        "playback stream not open";
      return transfer;
    }
    const std::string name = capture ? "capture" : "playback";
    int total = 0;
    int empty_polls = 0;
    while (total < frames) {
      const int ready = snd_pcm_wait(pcm, kIoTimeoutMs);
      if (ready < 0) {
        return classify(ready, name + " wait");
      }
      if (ready == 0) {
        transfer.result = AudioIoResult::kTimeout;
        transfer.frames = total;
        return transfer;
      }
      const size_t offset = static_cast<size_t>(total) *
        static_cast<size_t>(config_.channels);
      snd_pcm_sframes_t rc = 0;
      if (capture) {
        rc = snd_pcm_readi(pcm, interleaved + offset, frames - total);
      } else {
        rc = snd_pcm_writei(pcm, interleaved + offset, frames - total);
      }
      if (rc < 0) {
        if (rc == -EAGAIN) {
          if (++empty_polls >= 10) {
            transfer.result = AudioIoResult::kTimeout;
            transfer.frames = total;
            return transfer;
          }
          continue;
        }
        return classify(static_cast<int>(rc), name + " transfer");
      }
      if (rc == 0) {
        if (++empty_polls >= 10) {
          transfer.result = AudioIoResult::kTimeout;
          transfer.frames = total;
          return transfer;
        }
        continue;
      }
      empty_polls = 0;
      total += static_cast<int>(rc);
    }
    transfer.result = AudioIoResult::kOk;
    transfer.frames = total;
    return transfer;
  }

  AudioIoTransfer classify(int code, const std::string & context) const
  {
    AudioIoTransfer transfer;
    transfer.error_code = code;
    transfer.error = context + ": " + alsa_error(code);
    if (code == -EPIPE || code == -ESTRPIPE) {
      transfer.result = AudioIoResult::kXrun;
    } else if (code == -EAGAIN) {
      transfer.result = AudioIoResult::kTimeout;
    } else {
      transfer.result = AudioIoResult::kError;
    }
    return transfer;
  }

  bool start_stream(snd_pcm_t * pcm, const char * name, std::string & error)
  {
    error.clear();
    if (pcm == nullptr) {
      error = std::string(name) + " stream not open";
      return false;
    }
    if (snd_pcm_state(pcm) == SND_PCM_STATE_RUNNING) {
      return true;
    }
    const int rc = snd_pcm_start(pcm);
    if (rc < 0) {
      error = std::string("snd_pcm_start(") + name + "): " + alsa_error(rc);
      return false;
    }
    return true;
  }

  bool set_capture_gain_elem(
    snd_mixer_elem_t * elem, int raw, std::string & error)
  {
    long minimum = 0;  // NOLINT(runtime/int)
    long maximum = 0;  // NOLINT(runtime/int)
    if (snd_mixer_selem_get_capture_volume_range(
        elem, &minimum, &maximum) < 0)
    {
      error = "capture gain range unavailable";
      return false;
    }
    const long value = std::clamp<long>(raw, minimum, maximum);  // NOLINT(runtime/int)
    const int rc = snd_mixer_selem_set_capture_volume_all(elem, value);
    if (rc < 0) {
      error = "set_capture_volume: " + alsa_error(rc);
      return false;
    }
    return true;
  }

  void open_mixer()
  {
    mixer_available_ = false;
    mixer_error_.clear();
    volume_elem_ = nullptr;
    capture_mute_elem_ = nullptr;
    capture_mute_volume_elem_ = nullptr;
    gain_left_elem_ = nullptr;
    gain_right_elem_ = nullptr;
    int rc = snd_mixer_open(&mixer_, 0);
    if (rc < 0) {
      mixer_ = nullptr;
      mixer_error_ = "snd_mixer_open: " + alsa_error(rc);
      return;
    }
    rc = snd_mixer_attach(mixer_, config_.mixer_device.c_str());
    if (rc < 0) {
      mixer_error_ = "snd_mixer_attach(" + config_.mixer_device + "): " +
        alsa_error(rc);
      snd_mixer_close(mixer_);
      mixer_ = nullptr;
      return;
    }
    rc = snd_mixer_selem_register(mixer_, nullptr, nullptr);
    if (rc < 0) {
      mixer_error_ = "snd_mixer_selem_register: " + alsa_error(rc);
      snd_mixer_close(mixer_);
      mixer_ = nullptr;
      return;
    }
    rc = snd_mixer_load(mixer_);
    if (rc < 0) {
      mixer_error_ = "snd_mixer_load: " + alsa_error(rc);
      snd_mixer_close(mixer_);
      mixer_ = nullptr;
      return;
    }
    volume_elem_ = find_simple_elem(mixer_, config_.volume_control);
    if (volume_elem_ != nullptr &&
      !snd_mixer_selem_has_playback_volume(volume_elem_))
    {
      volume_elem_ = nullptr;
    }
    if (volume_elem_ == nullptr) {
      mixer_error_ = "volume control not found: " + config_.volume_control;
    } else {
      mixer_available_ = true;
    }
    capture_mute_elem_ =
      find_simple_elem(mixer_, config_.capture_mute_control);
    if (capture_mute_elem_ != nullptr &&
      !snd_mixer_selem_has_capture_switch(capture_mute_elem_))
    {
      capture_mute_elem_ = nullptr;
    }
    if (capture_mute_elem_ == nullptr) {
      capture_mute_volume_elem_ = find_simple_elem(
        mixer_, config_.capture_mute_fallback_control);
      if (capture_mute_volume_elem_ != nullptr &&
        !snd_mixer_selem_has_capture_volume(capture_mute_volume_elem_))
      {
        capture_mute_volume_elem_ = nullptr;
      }
      if (capture_mute_volume_elem_ == nullptr && mixer_error_.empty()) {
        mixer_error_ = "capture mute control not found: " +
          config_.capture_mute_control;
      }
    }
    gain_left_elem_ =
      find_simple_elem(mixer_, config_.capture_gain_left_control);
    if (gain_left_elem_ != nullptr &&
      !snd_mixer_selem_has_capture_volume(gain_left_elem_))
    {
      gain_left_elem_ = nullptr;
    }
    gain_right_elem_ =
      find_simple_elem(mixer_, config_.capture_gain_right_control);
    if (gain_right_elem_ != nullptr &&
      !snd_mixer_selem_has_capture_volume(gain_right_elem_))
    {
      gain_right_elem_ = nullptr;
    }
    if ((gain_left_elem_ == nullptr || gain_right_elem_ == nullptr) &&
      mixer_error_.empty())
    {
      mixer_error_ = "capture gain controls not found";
    }
  }

  AudioConfig config_;
  std::string device_;
  snd_pcm_t * capture_ = nullptr;
  snd_pcm_t * playback_ = nullptr;
  snd_mixer_t * mixer_ = nullptr;
  snd_mixer_elem_t * volume_elem_ = nullptr;
  snd_mixer_elem_t * capture_mute_elem_ = nullptr;
  snd_mixer_elem_t * capture_mute_volume_elem_ = nullptr;
  snd_mixer_elem_t * gain_left_elem_ = nullptr;
  snd_mixer_elem_t * gain_right_elem_ = nullptr;
  bool mixer_available_ = false;
  std::string mixer_error_;
};
}  // namespace

std::unique_ptr<AudioIo> create_alsa_audio_io()
{
  return std::make_unique<AlsaAudioIo>();
}
}  // namespace robot_webrtc::av

#else

namespace robot_webrtc::av
{
std::unique_ptr<AudioIo> create_alsa_audio_io()
{
  return nullptr;
}
}  // namespace robot_webrtc::av

#endif
