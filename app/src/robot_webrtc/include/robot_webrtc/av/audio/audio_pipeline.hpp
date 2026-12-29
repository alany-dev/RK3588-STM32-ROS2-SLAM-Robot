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

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "robot_webrtc/av/audio/audio_codec.hpp"
#include "robot_webrtc/av/audio/audio_config.hpp"
#include "robot_webrtc/av/audio/audio_io.hpp"
#include "robot_webrtc/av/audio/audio_types.hpp"
#include "robot_webrtc/av/audio/echo_canceller.hpp"
#include "robot_webrtc/common/time/clock.hpp"

namespace robot_webrtc::av
{
// Factories allow deterministic host tests with fake ALSA/Opus/AEC backends.
struct AudioPipelineDependencies
{
  std::function<std::unique_ptr<AudioIo>()> create_io;
  std::function<std::unique_ptr<AudioCodec>(
      const AudioConfig &, std::string &)> create_codec;
  std::function<std::unique_ptr<EchoCanceller>(
      const AudioConfig &, std::string &)> create_aec;
  common::NowFn now_fn = common::monotonic_now_ns;
};

// Real board factories: ALSA + Opus + WebRTC APM. Missing optional libraries
// resolve to nullptr with an error instead of failing the build.
AudioPipelineDependencies board_audio_dependencies();

// Full-duplex audio pipeline: ALSA 48 kHz stereo capture/playback downmixed to
// mono, Opus 20 ms encode, board AEC/NS/AGC, PTT/full-duplex policy, mute and
// volume control, half-duplex fallback and xrun recovery.
//
// Threading contract: the set_*/push_remote_packet/take_encoded_packet/audio_*
// control and queue entry points are thread-safe (atomics plus two mutexes).
// open()/try_open()/process_period()/reopen_after_failure() share the ALSA,
// codec and AEC handles, so process_period() is the single writer of stream
// state and must be the only caller while the worker runs: open() before
// start(), close() after stop(). Tests drive process_period() directly with
// fake backends instead of the worker thread.
class AudioPipeline : public AudioControlPort, public AudioPacketPort
{
public:
  explicit AudioPipeline(
    AudioConfig config,
    AudioPipelineDependencies deps = board_audio_dependencies());
  ~AudioPipeline() override;
  AudioPipeline(const AudioPipeline &) = delete;
  AudioPipeline & operator=(const AudioPipeline &) = delete;

  // Opens codec/AEC/PCM (primary then fallback) and applies the initial mixer
  // state. On failure `error` explains why; start() still keeps retrying in
  // the worker with reopen_backoff_ms, so a late device becomes available.
  bool open(std::string & error);
  // Starts the audio thread. Safe to call after a failed open().
  void start();
  void stop();
  // Stops the thread and closes codec/AEC/PCM and the mixer.
  void close();
  bool is_open() const;
  bool running() const;
  // Processes one period (20 ms by default). Called by the audio thread;
  // public so tests can drive the pipeline deterministically with fakes.
  void process_period();

  // Runtime controls (thread-safe, applied at the next period).
  void set_ptt_active(bool active);
  void set_ptt_mode(bool ptt_mode);
  void set_mic_muted(bool muted);
  void set_speaker_muted(bool muted);
  bool set_volume(double volume, std::string & error);
  // Browser -> robot Opus packet (enqueued from any thread, bounded queue).
  void push_remote_packet(const uint8_t * data, size_t size);
  // Robot -> browser Opus packet (ticket 12 drains this onto the audio track).
  bool take_encoded_packet(EncodedAudioPacket & out);

  // AudioControlPort.
  AudioMediaState audio_media_state() const override;
  bool apply_audio_control(
    const AudioControlRequest & request, std::string & error) override;
  void release_ptt() override;

  AudioStatus status() const;
  const AudioConfig & config() const {return config_;}
  // Ticket 22 manual degradation controls: hold|retry|auto.
  bool apply_manual_action(const std::string & action, std::string & error);

private:
  bool try_open(std::string & error);
  bool open_device(const std::string & device, std::string & error);
  void close_io();
  void worker_loop();
  void apply_pending_mixer(bool effective_mic_muted);
  void handle_capture_xrun(int error_code, const std::string & message);
  void handle_playback_xrun(int error_code, const std::string & message);
  void reopen_after_failure(const std::string & reason);
  void disable_aec(const std::string & reason);
  void set_last_error(const std::string & message);
  void clear_remote_queue();
  bool pop_remote_packet(std::vector<uint8_t> & out);
  void push_encoded_packet(EncodedAudioPacket && packet);
  void refresh_effective_mute_locked();
  void sync_config_to_status_locked();
  void maybe_probe_primary(int64_t now_ns);

  AudioConfig config_;
  AudioPipelineDependencies deps_;
  std::unique_ptr<AudioIo> io_;
  std::unique_ptr<AudioCodec> codec_;
  std::unique_ptr<EchoCanceller> aec_;
  std::string device_;
  bool opened_ = false;
  bool had_open_ = false;
  bool aec_available_ = false;
  bool aec_init_attempted_ = false;
  bool aec_disabled_ = false;
  std::string aec_error_;
  bool mixer_ok_ = false;
  std::string mixer_error_;
  int64_t next_open_attempt_ns_ = 0;
  bool manual_hold_ = false;
  bool manual_retry_active_ = false;
  bool primary_trial_ = false;
  int primary_healthy_count_ = 0;
  int64_t primary_last_healthy_ns_ = 0;
  int64_t next_primary_probe_ns_ = 0;
  int64_t primary_probe_backoff_ns_ = 30'000'000'000LL;
  std::atomic<bool> manual_hold_requested_{false};
  std::atomic<bool> manual_retry_requested_{false};
  std::atomic<bool> auto_requested_{false};

  std::atomic<bool> worker_running_{false};
  std::atomic<bool> worker_stop_{false};
  std::thread worker_thread_;

  std::atomic<bool> ptt_active_{false};
  std::atomic<bool> ptt_mode_{true};
  std::atomic<bool> mic_muted_{false};
  std::atomic<bool> speaker_muted_{false};
  std::atomic<double> volume_{1.0};

  mutable std::mutex queue_mutex_;
  std::deque<std::vector<uint8_t>> remote_queue_;
  std::deque<EncodedAudioPacket> encoded_queue_;

  mutable std::mutex status_mutex_;
  AudioStatus status_;

  // Audio-thread-only state.
  int hangover_periods_ = 0;
  int aec_error_streak_ = 0;
  int failure_streak_ = 0;
  int applied_volume_raw_ = -1;
  int applied_capture_mute_ = -1;
  int applied_capture_gain_ = -1;
  uint64_t tx_sequence_ = 0;
  std::vector<int16_t> capture_stereo_;
  std::vector<int16_t> playback_stereo_;
  std::vector<int16_t> capture_mono_;
  std::vector<int16_t> playback_mono_;
  std::vector<int16_t> processed_mono_;
  std::vector<uint8_t> encode_packet_;
  std::vector<uint8_t> remote_packet_;
};
}  // namespace robot_webrtc::av
