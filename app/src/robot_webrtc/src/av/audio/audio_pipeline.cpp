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

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <string>
#include <utility>
#include <vector>

#include "robot_webrtc/av/audio/audio_diagnostics.hpp"
#include "robot_webrtc/av/audio/audio_policy.hpp"
#include "robot_webrtc/common/time/clock.hpp"

namespace robot_webrtc::av
{
namespace
{
int64_t ms_to_ns(int ms)
{
  return static_cast<int64_t>(std::max(0, ms)) * 1'000'000LL;
}
}  // namespace

AudioPipeline::AudioPipeline(
  AudioConfig config, AudioPipelineDependencies deps)
: config_(std::move(config)), deps_(std::move(deps))
{
  if (!deps_.now_fn) {
    deps_.now_fn = common::monotonic_now_ns;
  }
  // Defensive only: valid configs come from validate_audio_config(); fall back
  // through AudioConfig so the default values keep a single source of truth.
  const AudioConfig defaults;
  if (config_.sample_rate <= 0) {
    config_.sample_rate = defaults.sample_rate;
  }
  if (config_.period_frames <= 0) {
    config_.period_frames = defaults.period_frames;
  }
  std::string recovery_error;
  if (!common::valid_fallback_config(config_.recovery, recovery_error)) {
    config_.recovery = defaults.recovery;
  }
  primary_probe_backoff_ns_ = config_.recovery.probe_interval_ns;
  ptt_mode_.store(config_.ptt_mode);
  volume_.store(std::clamp(config_.volume_percent / 100.0, 0.0, 1.0));
  const size_t period = static_cast<size_t>(config_.period_frames);
  capture_stereo_.assign(period * 2, 0);
  playback_stereo_.assign(period * 2, 0);
  capture_mono_.assign(period, 0);
  playback_mono_.assign(period, 0);
  processed_mono_.assign(period, 0);
  encode_packet_.reserve(config_.max_packet_bytes);
  {
    std::lock_guard<std::mutex> lock(status_mutex_);
    sync_config_to_status_locked();
    refresh_effective_mute_locked();
  }
}

AudioPipeline::~AudioPipeline()
{
  close();
}

void AudioPipeline::sync_config_to_status_locked()
{
  status_.enabled = config_.enabled;
  status_.aec_enabled = config_.aec_enabled;
  status_.aec_delay_ms = config_.aec_delay_ms;
  status_.device_requested = config_.device;
  status_.device = config_.device;
  status_.mixer_device = config_.mixer_device;
  status_.sample_rate = config_.sample_rate;
  status_.channels = config_.channels;
  status_.period_frames = config_.period_frames;
  status_.period_ms = audio_period_ms(config_);
  status_.periods = config_.periods;
  status_.buffer_ms = audio_buffer_ms(config_);
  status_.ptt_mode = config_.ptt_mode;
  status_.ptt_active = false;
  status_.mic_mute_requested = false;
  status_.speaker_muted = false;
  status_.volume = std::clamp(config_.volume_percent / 100.0, 0.0, 1.0);
  status_.volume_raw = volume_percent_to_raw(
    config_.volume_percent, config_.volume_raw_min, config_.volume_raw_max,
    config_.volume_db_step);
  status_.capture_gain_raw =
    config_.apply_capture_gain ? config_.capture_gain_raw : 0;
  status_.aec_available = false;
  // Enabled audio is degraded (half-duplex) until AEC is proven available.
  status_.degraded = config_.enabled;
}

void AudioPipeline::refresh_effective_mute_locked()
{
  AudioDegradeState degrade;
  degrade.aec_available = status_.aec_available;
  degrade.playback_active = status_.playback_active;
  status_.mic_mute_requested = mic_muted_.load();
  status_.mic_muted = status_.mic_mute_requested || degrade.mic_muted();
}

bool AudioPipeline::open(std::string & error)
{
  error.clear();
  if (!config_.enabled) {
    error = "audio_disabled";
    return false;
  }
  if (opened_) {
    return true;
  }
  if (try_open(error)) {
    return true;
  }
  next_open_attempt_ns_ =
    deps_.now_fn() + ms_to_ns(config_.reopen_backoff_ms);
  return false;
}

bool AudioPipeline::apply_manual_action(
  const std::string & action, std::string & error)
{
  error.clear();
  if (action == "auto") {
    auto_requested_.store(true);
    return true;
  }
  if (action != "hold" && action != "retry") {
    error = "unknown action " + action;
    return false;
  }
  AudioStatus snapshot;
  {
    std::lock_guard<std::mutex> lock(status_mutex_);
    snapshot = status_;
  }
  const bool degraded = !snapshot.available || snapshot.fallback_active ||
    !snapshot.aec_available;
  if (!degraded) {
    error = "audio is not degraded";
    return false;
  }
  if (action == "hold") {
    manual_hold_requested_.store(true);
    manual_retry_requested_.store(false);
  } else {
    manual_retry_requested_.store(true);
  }
  return true;
}

void AudioPipeline::maybe_probe_primary(int64_t now_ns)
{
  if (!opened_ || !io_) {
    return;
  }
  if (auto_requested_.exchange(false)) {
    manual_hold_ = false;
    manual_retry_active_ = false;
    primary_probe_backoff_ns_ = config_.recovery.probe_interval_ns;
    if (device_ != config_.device) {
      next_primary_probe_ns_ = now_ns + primary_probe_backoff_ns_;
    }
  }
  if (manual_hold_requested_.exchange(false)) {
    manual_hold_ = true;
    manual_retry_active_ = false;
  }
  if (manual_retry_requested_.exchange(false)) {
    manual_hold_ = true;
    manual_retry_active_ = true;
    primary_healthy_count_ = 0;
    primary_last_healthy_ns_ = 0;
    next_primary_probe_ns_ = now_ns;
    aec_init_attempted_ = false;
    if (!aec_available_) {
      aec_disabled_ = false;
      aec_.reset();
    }
    close_io();
    opened_ = false;
    return;
  }
  if (device_ == config_.device) {
    if (primary_trial_ || manual_retry_active_) {
      const bool spacing_elapsed = primary_healthy_count_ > 0 &&
        now_ns - primary_last_healthy_ns_ >=
        config_.recovery.healthy_window_spacing_ns;
      if (primary_healthy_count_ == 0) {
        primary_healthy_count_ = 1;
        primary_last_healthy_ns_ = now_ns;
        next_primary_probe_ns_ = now_ns +
          std::max<int64_t>(1, config_.recovery.healthy_window_spacing_ns);
      } else if (spacing_elapsed) {
        primary_healthy_count_++;
        primary_last_healthy_ns_ = now_ns;
        if (primary_healthy_count_ >= config_.recovery.healthy_windows) {
          primary_trial_ = false;
          manual_hold_ = false;
          manual_retry_active_ = false;
          primary_healthy_count_ = 0;
          primary_probe_backoff_ns_ = config_.recovery.probe_interval_ns;
        } else {
          next_primary_probe_ns_ = now_ns +
            std::max<int64_t>(1, config_.recovery.healthy_window_spacing_ns);
        }
      }
    }
    return;
  }
  if (manual_hold_ && !manual_retry_active_) {
    return;
  }
  if (!manual_retry_active_ && now_ns < next_primary_probe_ns_) {
    return;
  }
  close_io();
  opened_ = false;
  std::string error;
  if (try_open(error) && opened_) {
    if (device_ == config_.device) {
      primary_trial_ = true;
      manual_retry_active_ = false;
      primary_healthy_count_ = 1;
      primary_last_healthy_ns_ = now_ns;
      next_primary_probe_ns_ = now_ns +
        std::max<int64_t>(1, config_.recovery.healthy_window_spacing_ns);
    } else {
      primary_trial_ = false;
      primary_healthy_count_ = 0;
      primary_last_healthy_ns_ = 0;
      manual_retry_active_ = false;
      primary_probe_backoff_ns_ = std::min(
        config_.recovery.probe_max_backoff_ns,
        primary_probe_backoff_ns_ > config_.recovery.probe_max_backoff_ns / 2 ?
        config_.recovery.probe_max_backoff_ns : primary_probe_backoff_ns_ * 2);
      next_primary_probe_ns_ = now_ns + primary_probe_backoff_ns_;
    }
  } else {
    next_open_attempt_ns_ = now_ns + ms_to_ns(config_.reopen_backoff_ms);
    primary_trial_ = false;
    primary_healthy_count_ = 0;
    primary_last_healthy_ns_ = 0;
    manual_retry_active_ = false;
    primary_probe_backoff_ns_ = std::min(
      config_.recovery.probe_max_backoff_ns,
      primary_probe_backoff_ns_ > config_.recovery.probe_max_backoff_ns / 2 ?
      config_.recovery.probe_max_backoff_ns : primary_probe_backoff_ns_ * 2);
    next_primary_probe_ns_ = now_ns + primary_probe_backoff_ns_;
  }
}

bool AudioPipeline::try_open(std::string & error)
{
  error.clear();
  if (!codec_) {
    if (!deps_.create_codec) {
      error = "opus_unavailable: no codec factory";
    } else {
      std::string codec_error;
      codec_ = deps_.create_codec(config_, codec_error);
      if (!codec_) {
        error = "opus_unavailable" +
          (codec_error.empty() ? std::string() : ": " + codec_error);
      }
    }
  }
  if (!aec_init_attempted_) {
    aec_init_attempted_ = true;
    if (!config_.aec_enabled) {
      aec_available_ = false;
      aec_error_ = "disabled_by_config";
    } else if (!aec_disabled_) {
      if (!deps_.create_aec) {
        aec_available_ = false;
        aec_error_ = "aec_unavailable: no aec factory";
      } else {
        std::string aec_create_error;
        aec_ = deps_.create_aec(config_, aec_create_error);
        if (aec_) {
          aec_available_ = true;
          aec_error_.clear();
        } else {
          aec_available_ = false;
          aec_error_ = aec_create_error.empty() ?
            std::string("aec_init_failed") : aec_create_error;
        }
      }
    }
  }
  if (!aec_disabled_ && config_.aec_enabled) {
    aec_available_ = aec_ != nullptr;
  } else {
    aec_available_ = false;
  }
  if (!codec_) {
    // Without Opus there is no robot -> browser audio; report unavailable.
    {
      std::lock_guard<std::mutex> lock(status_mutex_);
      status_.open = false;
      status_.available = false;
      status_.aec_available = aec_available_;
      status_.aec_error = aec_error_;
      status_.degraded = config_.enabled && !aec_available_;
      status_.last_error = error;
      refresh_effective_mute_locked();
    }
    return false;
  }
  std::string primary_error;
  device_.clear();
  bool device_open = open_device(config_.device, primary_error);
  if (device_open) {
    device_ = config_.device;
  } else if (config_.fallback_device != config_.device) {
    device_open = open_device(config_.fallback_device, primary_error);
    if (device_open) {
      device_ = config_.fallback_device;
    }
  }
  if (!device_open) {
    error = primary_error.empty() ? "audio device open failed" : primary_error;
    {
      std::lock_guard<std::mutex> lock(status_mutex_);
      status_.open = false;
      status_.available = false;
      status_.fallback_active = false;
      status_.device = config_.device;
      status_.mixer_available = false;
      status_.mixer_error = mixer_error_;
      status_.aec_available = aec_available_;
      status_.aec_error = aec_error_;
      status_.degraded = config_.enabled && !aec_available_;
      status_.last_error = error;
      refresh_effective_mute_locked();
    }
    return false;
  }
  opened_ = true;
  hangover_periods_ = 0;
  failure_streak_ = 0;
  aec_error_streak_ = 0;
  next_open_attempt_ns_ = 0;
  {
    std::lock_guard<std::mutex> lock(status_mutex_);
    if (had_open_) {
      status_.reopens++;
    }
    had_open_ = true;
    status_.open = true;
    status_.available = true;
    status_.device = device_;
    status_.fallback_active = device_ != config_.device;
    status_.mixer_available = mixer_ok_;
    status_.mixer_error = mixer_error_;
    status_.aec_available = aec_available_;
    status_.aec_error = aec_error_;
    status_.degraded = config_.enabled && !aec_available_;
    status_.last_error.clear();
    if (applied_volume_raw_ >= 0) {
      status_.volume_raw = applied_volume_raw_;
    }
    status_.capture_gain_raw = config_.apply_capture_gain ?
      config_.capture_gain_raw : status_.capture_gain_raw;
    refresh_effective_mute_locked();
  }
  if (device_ != config_.device) {
    primary_trial_ = false;
    if (next_primary_probe_ns_ == 0) {
      next_primary_probe_ns_ = deps_.now_fn() +
        config_.recovery.probe_interval_ns;
    }
  }
  return true;
}

bool AudioPipeline::open_device(const std::string & device, std::string & error)
{
  error.clear();
  if (!deps_.create_io) {
    error = "audio_io_unavailable: no io factory";
    return false;
  }
  std::unique_ptr<AudioIo> io = deps_.create_io();
  if (!io) {
    error = "audio_io_unavailable: ALSA not built";
    return false;
  }
  if (!io->open(config_, device, error)) {
    if (error.empty()) {
      error = "audio device open failed: " + device;
    }
    return false;
  }
  mixer_ok_ = io->mixer_available();
  mixer_error_ = io->mixer_error();
  if (!mixer_ok_ && mixer_error_.empty()) {
    mixer_error_ = "mixer_unavailable";
  }
  applied_volume_raw_ = -1;
  applied_capture_mute_ = -1;
  applied_capture_gain_ = -1;
  if (mixer_ok_) {
    std::string mix_error;
    const int percent = static_cast<int>(
      std::lround(std::clamp(volume_.load(), 0.0, 1.0) * 100.0));
    const int raw = volume_percent_to_raw(
      percent, config_.volume_raw_min, config_.volume_raw_max,
      config_.volume_db_step);
    if (io->set_volume_raw(raw, mix_error)) {
      applied_volume_raw_ = raw;
    } else {
      applied_volume_raw_ = raw;
      mixer_error_ = mix_error.empty() ?
        std::string("volume_control_failed") : mix_error;
    }
    if (config_.apply_capture_gain) {
      if (io->set_capture_gain(config_.capture_gain_raw, mix_error)) {
        applied_capture_gain_ = config_.capture_gain_raw;
      } else {
        applied_capture_gain_ = config_.capture_gain_raw;
        if (mixer_error_.empty()) {
          mixer_error_ = mix_error.empty() ?
            std::string("capture_gain_control_failed") : mix_error;
        }
      }
    }
    const bool mute = mic_muted_.load();
    if (io->set_capture_mute(mute, mix_error)) {
      applied_capture_mute_ = mute ? 1 : 0;
    } else {
      applied_capture_mute_ = mute ? 1 : 0;
      if (mixer_error_.empty()) {
        mixer_error_ = mix_error.empty() ?
          std::string("capture_mute_control_failed") : mix_error;
      }
    }
  }
  // Prefill playback with silence before capture starts; otherwise the
  // playback stream underruns while the capture stream is already running.
  if (!io->prefill_playback(
      config_.period_frames, config_.prefill_periods, error))
  {
    io->close();
    if (error.empty()) {
      error = "playback_prefill_failed: " + device;
    }
    return false;
  }
  if (!io->start_playback(error)) {
    io->close();
    if (error.empty()) {
      error = "playback_start_failed: " + device;
    }
    return false;
  }
  if (!io->start_capture(error)) {
    io->close();
    if (error.empty()) {
      error = "capture_start_failed: " + device;
    }
    return false;
  }
  io_ = std::move(io);
  return true;
}

void AudioPipeline::close_io()
{
  if (io_) {
    if (io_->mixer_available() && applied_capture_mute_ > 0) {
      std::string error;
      io_->set_capture_mute(false, error);
    }
    io_->close();
    io_.reset();
  }
  opened_ = false;
  applied_volume_raw_ = -1;
  applied_capture_mute_ = -1;
  applied_capture_gain_ = -1;
  mixer_ok_ = false;
  mixer_error_.clear();
  {
    std::lock_guard<std::mutex> lock(status_mutex_);
    status_.open = false;
    status_.available = false;
    status_.fallback_active = false;
    status_.mixer_available = false;
    status_.playback_active = false;
    refresh_effective_mute_locked();
  }
}

void AudioPipeline::close()
{
  stop();
  close_io();
  codec_.reset();
  aec_.reset();
  aec_available_ = false;
  aec_init_attempted_ = false;
  aec_disabled_ = false;
  aec_error_.clear();
  next_open_attempt_ns_ = 0;
  {
    std::lock_guard<std::mutex> lock(status_mutex_);
    status_.aec_available = false;
    status_.aec_error.clear();
    status_.degraded = false;
    refresh_effective_mute_locked();
  }
}

void AudioPipeline::start()
{
  if (worker_running_.load()) {
    return;
  }
  worker_stop_.store(false);
  worker_running_.store(true);
  worker_thread_ = std::thread([this]() {worker_loop();});
}

void AudioPipeline::stop()
{
  if (!worker_running_.load()) {
    return;
  }
  worker_stop_.store(true);
  if (worker_thread_.joinable()) {
    worker_thread_.join();
  }
  worker_running_.store(false);
}

bool AudioPipeline::is_open() const
{
  return opened_;
}

bool AudioPipeline::running() const
{
  return worker_running_.load();
}

void AudioPipeline::worker_loop()
{
  const int64_t period_ns =
    static_cast<int64_t>(std::max(1, config_.period_frames)) * 1'000'000'000LL /
    std::max(1, config_.sample_rate);
  // The ALSA waits inside process_period() are the normal pacing: writing one
  // period per period keeps the 4-period buffer full. Do NOT add a
  // sleep_for(period - elapsed) on the common path: even a 0.1 ms timer
  // overshoot every period makes the loop slower than the hardware clock, so
  // the playback buffer drains and capture accumulates until a paired xrun
  // (about 13 s at 0.15 ms/period on this board). Only sleep when the period
  // returned without blocking (device closed, disabled, or a fake backend that
  // returns instantly) so the worker never busy-spins.
  const int64_t fast_path_ns = period_ns / 4;
  while (!worker_stop_.load()) {
    const int64_t begin_ns = deps_.now_fn();
    process_period();
    const int64_t elapsed_ns = deps_.now_fn() - begin_ns;
    if (!opened_) {
      std::this_thread::sleep_for(std::chrono::nanoseconds(period_ns));
    } else if (elapsed_ns < fast_path_ns) {
      std::this_thread::sleep_for(std::chrono::nanoseconds(period_ns - elapsed_ns));
    }
  }
}

void AudioPipeline::process_period()
{
  const int64_t period_start_ns = deps_.now_fn();
  if (!config_.enabled) {
    return;
  }
  if (!opened_ || !io_) {
    if (next_open_attempt_ns_ != 0 &&
      period_start_ns < next_open_attempt_ns_)
    {
      return;
    }
    std::string error;
    if (!try_open(error)) {
      next_open_attempt_ns_ =
        period_start_ns + ms_to_ns(config_.reopen_backoff_ms);
      return;
    }
    if (device_ != config_.device && next_primary_probe_ns_ == 0) {
      next_primary_probe_ns_ = period_start_ns +
        config_.recovery.probe_interval_ns;
    }
  }
  if (!io_ || !codec_) {
    return;
  }
  maybe_probe_primary(period_start_ns);
  if (!opened_ || !io_ || !codec_) {
    return;
  }
  AudioIo * io = io_.get();
  const int frames = config_.period_frames;
  const bool ptt_active = ptt_active_.load();
  const bool ptt_mode = ptt_mode_.load();
  const bool mic_mute_requested = mic_muted_.load();
  const bool speaker_muted = speaker_muted_.load();
  const double volume = std::clamp(volume_.load(), 0.0, 1.0);

  // 1. Browser -> robot playback. PTT mode only plays while held; speaker
  // mute always wins. The far reference for AEC is exactly this PCM.
  std::fill(playback_mono_.begin(), playback_mono_.end(), 0);
  bool played_remote = false;
  if (AudioPttPolicy{ptt_mode, ptt_active, speaker_muted}.browser_audio_allowed()) {
    if (pop_remote_packet(remote_packet_)) {
      const int decoded = codec_->decode(
        remote_packet_.data(), remote_packet_.size(), playback_mono_.data(),
        frames, false);
      if (decoded == frames) {
        played_remote = true;
        std::lock_guard<std::mutex> lock(status_mutex_);
        status_.decoded_packets++;
      } else {
        std::fill(playback_mono_.begin(), playback_mono_.end(), 0);
        std::lock_guard<std::mutex> lock(status_mutex_);
        status_.decode_errors++;
        status_.last_error = "opus_decode_failed";
      }
    }
  } else {
    clear_remote_queue();
    hangover_periods_ = 0;
  }
  bool playback_active = false;
  if (!speaker_muted) {
    if (played_remote) {
      hangover_periods_ = config_.half_duplex_hangover_periods;
      playback_active = true;
    } else if (hangover_periods_ > 0) {
      --hangover_periods_;
      playback_active = true;
    }
  } else {
    hangover_periods_ = 0;
  }
  // 2. Half-duplex fallback mutes the robot microphone while the speaker is
  // active when AEC is unavailable; local mic mute and PTT are independent.
  AudioDegradeState degrade;
  degrade.aec_available = aec_available_;
  degrade.playback_active = playback_active;
  const bool effective_mic_muted = mic_mute_requested || degrade.mic_muted();
  {
    std::lock_guard<std::mutex> lock(status_mutex_);
    status_.ptt_mode = ptt_mode;
    status_.ptt_active = ptt_active;
    status_.speaker_muted = speaker_muted;
    status_.volume = volume;
    status_.playback_active = playback_active;
    status_.mic_muted = effective_mic_muted;
    status_.mic_mute_requested = mic_mute_requested;
    status_.aec_available = aec_available_;
    status_.degraded = config_.enabled && !aec_available_;
  }
  apply_pending_mixer(effective_mic_muted);

  // 3. Write one playback period. Audio is mono upmixed to both channels.
  for (int i = 0; i < frames; ++i) {
    const int16_t sample = playback_mono_[i];
    playback_stereo_[static_cast<size_t>(i) * 2] = sample;
    playback_stereo_[static_cast<size_t>(i) * 2 + 1] = sample;
  }
  const AudioIoTransfer write =
    io->write_playback(playback_stereo_.data(), frames);
  if (write.result == AudioIoResult::kXrun) {
    handle_playback_xrun(write.error_code, write.error);
    return;
  }
  if (write.result == AudioIoResult::kTimeout) {
    std::lock_guard<std::mutex> lock(status_mutex_);
    status_.playback_timeouts++;
    return;
  }
  if (write.result != AudioIoResult::kOk || write.frames < frames) {
    {
      std::lock_guard<std::mutex> lock(status_mutex_);
      status_.io_errors++;
      status_.last_error = write.error.empty() ?
        std::string("playback_write_failed") : write.error;
    }
    ++failure_streak_;
    if (failure_streak_ >= config_.max_consecutive_failures) {
      reopen_after_failure("playback_write_failed");
    }
    return;
  }

  // 4. Read one capture period (stereo S16_LE) and downmix to mono.
  const AudioIoTransfer read =
    io->read_capture(capture_stereo_.data(), frames);
  if (read.result == AudioIoResult::kXrun) {
    handle_capture_xrun(read.error_code, read.error);
    return;
  }
  if (read.result == AudioIoResult::kTimeout) {
    std::lock_guard<std::mutex> lock(status_mutex_);
    status_.capture_timeouts++;
    return;
  }
  if (read.result != AudioIoResult::kOk || read.frames < frames) {
    {
      std::lock_guard<std::mutex> lock(status_mutex_);
      status_.io_errors++;
      status_.last_error = read.error.empty() ?
        std::string("capture_read_failed") : read.error;
    }
    ++failure_streak_;
    if (failure_streak_ >= config_.max_consecutive_failures) {
      reopen_after_failure("capture_read_failed");
    }
    return;
  }
  failure_streak_ = 0;
  for (int i = 0; i < frames; ++i) {
    const int32_t left = capture_stereo_[static_cast<size_t>(i) * 2];
    const int32_t right = capture_stereo_[static_cast<size_t>(i) * 2 + 1];
    capture_mono_[i] = static_cast<int16_t>((left + right) / 2);
  }

  // 5. Board AEC/NS/AGC in 10 ms frames. The far reference is the playback
  // PCM written this period. A processing error drops this period's packet
  // and, past the threshold, degrades to half-duplex.
  const int16_t * mic_pcm = capture_mono_.data();
  bool encode_ok = true;
  if (aec_ && aec_available_) {
    const int apm_frames = std::max(1, config_.sample_rate / 100);
    bool processed = true;
    for (int offset = 0; offset < frames; offset += apm_frames) {
      const int count = std::min(apm_frames, frames - offset);
      if (!aec_->process(
          capture_mono_.data() + offset, playback_mono_.data() + offset,
          count, processed_mono_.data() + offset))
      {
        processed = false;
        break;
      }
    }
    if (processed) {
      mic_pcm = processed_mono_.data();
      aec_error_streak_ = 0;
      std::lock_guard<std::mutex> lock(status_mutex_);
      status_.aec_blocks++;
    } else {
      encode_ok = false;
      ++aec_error_streak_;
      bool disable_now = false;
      {
        std::lock_guard<std::mutex> lock(status_mutex_);
        status_.aec_errors++;
        status_.last_error = "aec_process_failed";
        disable_now = aec_error_streak_ >= config_.aec_failure_threshold;
      }
      if (disable_now) {
        disable_aec("aec_process_failed");
      }
    }
  }

  // 6. Robot -> browser: Opus encode unless muted (local mute or half-duplex
  // gate). The sensor path keeps running while muted so state stays fresh.
  if (effective_mic_muted) {
    std::lock_guard<std::mutex> lock(status_mutex_);
    status_.mic_muted_blocks++;
  } else if (encode_ok) {
    encode_packet_.clear();
    const int bytes = codec_->encode(
      mic_pcm, frames, encode_packet_);
    if (bytes > 0) {
      EncodedAudioPacket packet;
      packet.data = encode_packet_;
      packet.capture_ts_mono_ns = period_start_ns;
      packet.encoded_ts_mono_ns = deps_.now_fn();
      packet.sequence = tx_sequence_++;
      packet.sample_rate = config_.sample_rate;
      packet.sample_count = frames;
      push_encoded_packet(std::move(packet));
      std::lock_guard<std::mutex> lock(status_mutex_);
      status_.encoded_packets++;
      status_.encoded_bytes += static_cast<uint64_t>(bytes);
    } else {
      std::lock_guard<std::mutex> lock(status_mutex_);
      status_.encode_errors++;
      status_.last_error = "opus_encode_failed";
    }
  }
  {
    std::lock_guard<std::mutex> lock(status_mutex_);
    status_.playback_blocks++;
    if (played_remote) {
      status_.playback_remote_blocks++;
    } else {
      status_.playback_silence_blocks++;
    }
    status_.capture_blocks++;
    status_.periods_processed++;
  }
}

void AudioPipeline::apply_pending_mixer(bool effective_mic_muted)
{
  const double volume = std::clamp(volume_.load(), 0.0, 1.0);
  const int percent = static_cast<int>(std::lround(volume * 100.0));
  const int raw = volume_percent_to_raw(
    percent, config_.volume_raw_min, config_.volume_raw_max,
    config_.volume_db_step);
  {
    std::lock_guard<std::mutex> lock(status_mutex_);
    status_.volume_raw = raw;
  }
  if (!io_ || !mixer_ok_) {
    return;
  }
  auto record_mixer_error = [this](const std::string & fallback, const std::string & error) {
      if (mixer_error_.empty()) {
        mixer_error_ = error.empty() ? fallback : error;
      }
      std::lock_guard<std::mutex> lock(status_mutex_);
      status_.mixer_error = mixer_error_;
    };
  if (raw != applied_volume_raw_) {
    std::string mix_error;
    if (!io_->set_volume_raw(raw, mix_error)) {
      record_mixer_error("volume_control_failed", mix_error);
    }
    applied_volume_raw_ = raw;
  }
  const int mute = effective_mic_muted ? 1 : 0;
  if (mute != applied_capture_mute_) {
    std::string mix_error;
    if (!io_->set_capture_mute(mute != 0, mix_error)) {
      record_mixer_error("capture_mute_control_failed", mix_error);
    }
    applied_capture_mute_ = mute;
  }
  if (config_.apply_capture_gain &&
    applied_capture_gain_ != config_.capture_gain_raw)
  {
    std::string mix_error;
    if (!io_->set_capture_gain(config_.capture_gain_raw, mix_error)) {
      record_mixer_error("capture_gain_control_failed", mix_error);
    }
    applied_capture_gain_ = config_.capture_gain_raw;
  }
}

void AudioPipeline::handle_capture_xrun(
  int error_code, const std::string & message)
{
  std::string error;
  bool recovered = false;
  if (io_ && io_->recover(true, error_code, error) &&
    io_->start_capture(error))
  {
    recovered = true;
  }
  if (recovered) {
    failure_streak_ = 0;
  } else {
    ++failure_streak_;
  }
  {
    std::lock_guard<std::mutex> lock(status_mutex_);
    status_.capture_xruns++;
    status_.last_capture_xrun_code = error_code;
    if (recovered) {
      status_.recoveries++;
    } else {
      status_.recover_failures++;
      status_.last_error = error.empty() ?
        (message.empty() ? std::string("capture_xrun") : message) : error;
    }
  }
  if (!recovered && failure_streak_ >= config_.max_consecutive_failures) {
    reopen_after_failure("capture xrun recovery failed");
  }
}

void AudioPipeline::handle_playback_xrun(
  int error_code, const std::string & message)
{
  std::string error;
  bool recovered = false;
  if (io_ && io_->recover(false, error_code, error) &&
    io_->prefill_playback(
      config_.period_frames, config_.prefill_periods, error) &&
    io_->start_playback(error))
  {
    recovered = true;
  }
  if (recovered) {
    failure_streak_ = 0;
  } else {
    ++failure_streak_;
  }
  {
    std::lock_guard<std::mutex> lock(status_mutex_);
    status_.playback_xruns++;
    status_.last_playback_xrun_code = error_code;
    if (recovered) {
      status_.recoveries++;
    } else {
      status_.recover_failures++;
      status_.last_error = error.empty() ?
        (message.empty() ? std::string("playback_xrun") : message) : error;
    }
  }
  if (!recovered && failure_streak_ >= config_.max_consecutive_failures) {
    reopen_after_failure("playback xrun recovery failed");
  }
}

void AudioPipeline::reopen_after_failure(const std::string & reason)
{
  close_io();
  std::string error;
  if (try_open(error)) {
    hangover_periods_ = 0;
    failure_streak_ = 0;
    aec_error_streak_ = 0;
    std::lock_guard<std::mutex> lock(status_mutex_);
    if (!reason.empty() && status_.last_error.empty()) {
      status_.last_error = reason;
    }
    if (device_ != config_.device) {
      primary_trial_ = false;
      primary_healthy_count_ = 0;
      primary_last_healthy_ns_ = 0;
      manual_retry_active_ = false;
      next_primary_probe_ns_ = deps_.now_fn() + primary_probe_backoff_ns_;
    }
    return;
  }
  next_open_attempt_ns_ =
    deps_.now_fn() + ms_to_ns(config_.reopen_backoff_ms);
  {
    std::lock_guard<std::mutex> lock(status_mutex_);
    status_.reopen_failures++;
    status_.last_error = error.empty() ?
      ("reopen_failed: " + reason) : error;
  }
}

void AudioPipeline::disable_aec(const std::string & reason)
{
  aec_.reset();
  aec_available_ = false;
  aec_disabled_ = true;
  aec_error_ = reason;
  {
    std::lock_guard<std::mutex> lock(status_mutex_);
    status_.aec_available = false;
    status_.aec_error = reason;
    status_.degraded = config_.enabled;
    status_.aec_disabled_events++;
    if (status_.last_error.empty()) {
      status_.last_error = reason;
    }
    refresh_effective_mute_locked();
  }
}

void AudioPipeline::set_last_error(const std::string & message)
{
  std::lock_guard<std::mutex> lock(status_mutex_);
  status_.last_error = message;
}

void AudioPipeline::clear_remote_queue()
{
  size_t dropped = 0;
  {
    std::lock_guard<std::mutex> lock(queue_mutex_);
    dropped = remote_queue_.size();
    remote_queue_.clear();
  }
  std::lock_guard<std::mutex> lock(status_mutex_);
  status_.remote_dropped += dropped;
  status_.remote_packets_in_queue = 0;
}

bool AudioPipeline::pop_remote_packet(std::vector<uint8_t> & out)
{
  size_t depth = 0;
  bool got = false;
  {
    std::lock_guard<std::mutex> lock(queue_mutex_);
    if (!remote_queue_.empty()) {
      out = std::move(remote_queue_.front());
      remote_queue_.pop_front();
      got = true;
      depth = remote_queue_.size();
    }
  }
  if (got) {
    std::lock_guard<std::mutex> lock(status_mutex_);
    status_.remote_packets_in_queue = depth;
  }
  return got;
}

void AudioPipeline::push_encoded_packet(EncodedAudioPacket && packet)
{
  bool dropped = false;
  size_t depth = 0;
  {
    std::lock_guard<std::mutex> lock(queue_mutex_);
    if (encoded_queue_.size() >= config_.encoded_queue_packets) {
      encoded_queue_.pop_front();
      dropped = true;
    }
    encoded_queue_.push_back(std::move(packet));
    depth = encoded_queue_.size();
  }
  std::lock_guard<std::mutex> lock(status_mutex_);
  if (dropped) {
    status_.encoded_dropped++;
  }
  status_.encoded_packets_in_queue = depth;
}

void AudioPipeline::set_ptt_active(bool active)
{
  const bool was = ptt_active_.exchange(active);
  if (!active && was) {
    clear_remote_queue();
  }
  std::lock_guard<std::mutex> lock(status_mutex_);
  status_.ptt_active = active;
  refresh_effective_mute_locked();
}

void AudioPipeline::set_ptt_mode(bool ptt_mode)
{
  ptt_mode_.store(ptt_mode);
  std::lock_guard<std::mutex> lock(status_mutex_);
  status_.ptt_mode = ptt_mode;
}

void AudioPipeline::set_mic_muted(bool muted)
{
  mic_muted_.store(muted);
  std::lock_guard<std::mutex> lock(status_mutex_);
  refresh_effective_mute_locked();
}

void AudioPipeline::set_speaker_muted(bool muted)
{
  speaker_muted_.store(muted);
  if (muted) {
    clear_remote_queue();
  }
  std::lock_guard<std::mutex> lock(status_mutex_);
  status_.speaker_muted = muted;
  refresh_effective_mute_locked();
}

bool AudioPipeline::set_volume(double volume, std::string & error)
{
  error.clear();
  if (!std::isfinite(volume) || volume < 0.0 || volume > 1.0) {
    error = "volume out of range";
    return false;
  }
  volume_.store(volume);
  std::lock_guard<std::mutex> lock(status_mutex_);
  status_.volume = volume;
  return true;
}

void AudioPipeline::push_remote_packet(const uint8_t * data, size_t size)
{
  if (data == nullptr || size == 0 || size > config_.max_packet_bytes) {
    std::lock_guard<std::mutex> lock(status_mutex_);
    status_.remote_dropped++;
    return;
  }
  const bool allowed = !speaker_muted_.load() &&
    (!ptt_mode_.load() || ptt_active_.load());
  if (!allowed) {
    std::lock_guard<std::mutex> lock(status_mutex_);
    status_.remote_dropped++;
    return;
  }
  bool dropped = false;
  size_t depth = 0;
  {
    std::lock_guard<std::mutex> lock(queue_mutex_);
    if (remote_queue_.size() >= config_.remote_queue_packets) {
      remote_queue_.pop_front();
      dropped = true;
    }
    remote_queue_.emplace_back(data, data + size);
    depth = remote_queue_.size();
  }
  std::lock_guard<std::mutex> lock(status_mutex_);
  if (dropped) {
    status_.remote_dropped++;
  }
  status_.remote_packets_in_queue = depth;
}

bool AudioPipeline::take_encoded_packet(EncodedAudioPacket & out)
{
  size_t depth = 0;
  bool got = false;
  {
    std::lock_guard<std::mutex> lock(queue_mutex_);
    if (!encoded_queue_.empty()) {
      out = std::move(encoded_queue_.front());
      encoded_queue_.pop_front();
      got = true;
      depth = encoded_queue_.size();
    }
  }
  if (got) {
    std::lock_guard<std::mutex> lock(status_mutex_);
    status_.encoded_packets_in_queue = depth;
  }
  return got;
}

void AudioPipeline::release_ptt()
{
  set_ptt_active(false);
}

bool AudioPipeline::apply_audio_control(
  const AudioControlRequest & request, std::string & error)
{
  error.clear();
  if (!config_.enabled) {
    error = "audio_disabled";
    return false;
  }
  const bool any = request.has_ptt_active || request.has_ptt_mode ||
    request.has_mic_muted || request.has_speaker_muted || request.has_volume;
  if (!any) {
    error = "no_audio_fields";
    return false;
  }
  if (request.has_volume &&
    (!std::isfinite(request.volume) || request.volume < 0.0 ||
    request.volume > 1.0))
  {
    error = "volume out of range";
    return false;
  }
  if (request.has_ptt_active) {
    set_ptt_active(request.ptt_active);
  }
  if (request.has_ptt_mode) {
    set_ptt_mode(request.ptt_mode);
  }
  if (request.has_mic_muted) {
    set_mic_muted(request.mic_muted);
  }
  if (request.has_speaker_muted) {
    set_speaker_muted(request.speaker_muted);
  }
  if (request.has_volume) {
    return set_volume(request.volume, error);
  }
  return true;
}

AudioMediaState AudioPipeline::audio_media_state() const
{
  return audio_media_state_from_status(status());
}

AudioStatus AudioPipeline::status() const
{
  std::lock_guard<std::mutex> lock(status_mutex_);
  AudioStatus out = status_;
  out.running = worker_running_.load();
  out.ptt_mode = ptt_mode_.load();
  out.ptt_active = ptt_active_.load();
  out.speaker_muted = speaker_muted_.load();
  out.volume = volume_.load();
  out.mic_mute_requested = mic_muted_.load();
  out.mic_muted = out.mic_mute_requested ||
    (!out.aec_available && out.playback_active);
  return out;
}
}  // namespace robot_webrtc::av
