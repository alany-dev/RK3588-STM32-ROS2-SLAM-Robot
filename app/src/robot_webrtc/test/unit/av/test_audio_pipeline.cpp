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
#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <deque>
#include <memory>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "robot_webrtc/av/audio/audio_codec.hpp"
#include "robot_webrtc/av/audio/audio_io.hpp"
#include "robot_webrtc/av/audio/audio_pipeline.hpp"

namespace
{
using robot_webrtc::av::AudioCodec;
using robot_webrtc::av::AudioConfig;
using robot_webrtc::av::AudioControlRequest;
using robot_webrtc::av::AudioIo;
using robot_webrtc::av::AudioIoResult;
using robot_webrtc::av::AudioIoTransfer;
using robot_webrtc::av::AudioPipeline;
using robot_webrtc::av::AudioPipelineDependencies;
using robot_webrtc::av::AudioStatus;
using robot_webrtc::av::EchoCanceller;
using robot_webrtc::av::EncodedAudioPacket;

struct FakeIoShared
{
  bool fail_open = false;
  std::vector<std::string> fail_devices;
  std::string open_error = "fake open failed";
  bool mixer_ok = true;
  std::string mixer_error;
  int open_count = 0;
  int close_count = 0;
  std::vector<std::string> opened_devices;
  std::vector<int> volume_history;
  std::vector<bool> mute_history;
  std::vector<int> gain_history;
  int prefill_calls = 0;
  int prefill_frames = 0;
  int prefill_periods = 0;
  int start_capture_calls = 0;
  int start_playback_calls = 0;
  int recover_capture_calls = 0;
  int recover_playback_calls = 0;
  int recover_failures_remaining = 0;
  std::deque<AudioIoResult> read_results;
  std::deque<AudioIoResult> write_results;
  int16_t capture_left = 1000;
  int16_t capture_right = 1000;
  std::vector<std::vector<int16_t>> playback_history;
};

class FakeAudioIo : public AudioIo
{
public:
  explicit FakeAudioIo(std::shared_ptr<FakeIoShared> shared)
  : shared_(std::move(shared)) {}
  ~FakeAudioIo() override {close();}

  bool open(
    const AudioConfig &, const std::string & device,
    std::string & error) override
  {
    shared_->open_count++;
    shared_->opened_devices.push_back(device);
    device_ = device;
    const bool listed = std::find(
      shared_->fail_devices.begin(), shared_->fail_devices.end(), device) !=
      shared_->fail_devices.end();
    if (shared_->fail_open || listed) {
      error = shared_->open_error;
      return false;
    }
    opened_ = true;
    return true;
  }

  void close() override
  {
    if (opened_) {
      opened_ = false;
      shared_->close_count++;
    }
  }

  bool is_open() const override {return opened_;}
  const std::string & device() const override {return device_;}

  AudioIoTransfer read_capture(int16_t * interleaved, int frames) override
  {
    return transfer(true, interleaved, frames);
  }

  AudioIoTransfer write_playback(
    const int16_t * interleaved, int frames) override
  {
    AudioIoTransfer result =
      transfer(false, const_cast<int16_t *>(interleaved), frames);
    if (result.result == AudioIoResult::kOk) {
      std::vector<int16_t> left;
      left.reserve(static_cast<size_t>(frames));
      for (int i = 0; i < frames; ++i) {
        left.push_back(interleaved[static_cast<size_t>(i) * 2]);
      }
      shared_->playback_history.push_back(std::move(left));
    }
    return result;
  }

  bool recover(bool capture, int, std::string & error) override
  {
    if (capture) {
      shared_->recover_capture_calls++;
    } else {
      shared_->recover_playback_calls++;
    }
    if (shared_->recover_failures_remaining > 0) {
      shared_->recover_failures_remaining--;
      error = "fake recover failed";
      return false;
    }
    return true;
  }

  bool prefill_playback(int frames, int periods, std::string &) override
  {
    shared_->prefill_calls++;
    shared_->prefill_frames = frames;
    shared_->prefill_periods = periods;
    return true;
  }

  bool start_capture(std::string &) override
  {
    shared_->start_capture_calls++;
    return true;
  }

  bool start_playback(std::string &) override
  {
    shared_->start_playback_calls++;
    return true;
  }

  bool mixer_available() const override {return shared_->mixer_ok;}
  const std::string & mixer_error() const override {return shared_->mixer_error;}

  bool set_volume_raw(int raw, std::string &) override
  {
    if (!shared_->mixer_ok) {
      return false;
    }
    shared_->volume_history.push_back(raw);
    return true;
  }

  bool set_capture_mute(bool muted, std::string &) override
  {
    if (!shared_->mixer_ok) {
      return false;
    }
    shared_->mute_history.push_back(muted);
    return true;
  }

  bool set_capture_gain(int raw, std::string &) override
  {
    if (!shared_->mixer_ok) {
      return false;
    }
    shared_->gain_history.push_back(raw);
    return true;
  }

private:
  AudioIoTransfer transfer(bool capture, int16_t * interleaved, int frames)
  {
    AudioIoTransfer transfer;
    std::deque<AudioIoResult> & queue =
      capture ? shared_->read_results : shared_->write_results;
    if (!queue.empty()) {
      const AudioIoResult result = queue.front();
      queue.pop_front();
      if (result != AudioIoResult::kOk) {
        transfer.result = result;
        transfer.error_code = result == AudioIoResult::kXrun ? -32 : -5;
        transfer.error = capture ? "fake capture xrun" : "fake playback xrun";
        return transfer;
      }
    }
    if (capture) {
      for (int i = 0; i < frames; ++i) {
        interleaved[static_cast<size_t>(i) * 2] = shared_->capture_left;
        interleaved[static_cast<size_t>(i) * 2 + 1] = shared_->capture_right;
      }
    }
    transfer.result = AudioIoResult::kOk;
    transfer.frames = frames;
    return transfer;
  }

  std::shared_ptr<FakeIoShared> shared_;
  std::string device_;
  bool opened_ = false;
};

struct FakeCodecShared
{
  bool create_fails = false;
  bool encode_fails = false;
  bool decode_fails = false;
  int packet_size = 80;
  int16_t decoded_value = 777;
  int encode_calls = 0;
  int decode_calls = 0;
  std::vector<std::vector<int16_t>> encoded_inputs;
  std::vector<std::vector<uint8_t>> decoded_packets;
};

class FakeAudioCodec : public AudioCodec
{
public:
  explicit FakeAudioCodec(std::shared_ptr<FakeCodecShared> shared)
  : shared_(std::move(shared)) {}

  const char * name() const override {return "fake_opus";}

  int encode(
    const int16_t * pcm, int frame_samples,
    std::vector<uint8_t> & packet) override
  {
    shared_->encode_calls++;
    shared_->encoded_inputs.emplace_back(pcm, pcm + frame_samples);
    if (shared_->encode_fails) {
      return -1;
    }
    packet.assign(static_cast<size_t>(shared_->packet_size), 0x5a);
    return shared_->packet_size;
  }

  int decode(
    const uint8_t * data, size_t size, int16_t * pcm, int max_samples,
    bool) override
  {
    shared_->decode_calls++;
    if (data != nullptr && size > 0) {
      shared_->decoded_packets.emplace_back(data, data + size);
    }
    if (shared_->decode_fails) {
      return -1;
    }
    std::fill(pcm, pcm + max_samples, shared_->decoded_value);
    return max_samples;
  }

private:
  std::shared_ptr<FakeCodecShared> shared_;
};

struct FakeAecShared
{
  bool create_fails = false;
  std::string create_error = "aec init failed";
  int process_calls = 0;
  int fail_remaining = 0;
  int frames_seen = 0;
  std::vector<int16_t> last_near;
  std::vector<int16_t> last_far;
};

class FakeEchoCanceller : public EchoCanceller
{
public:
  explicit FakeEchoCanceller(std::shared_ptr<FakeAecShared> shared)
  : shared_(std::move(shared)) {}

  const char * name() const override {return "fake_aec";}

  bool process(
    const int16_t * near, const int16_t * far, int frames,
    int16_t * out) override
  {
    shared_->process_calls++;
    shared_->frames_seen += frames;
    shared_->last_near.assign(near, near + frames);
    shared_->last_far.assign(far, far + frames);
    if (shared_->fail_remaining > 0) {
      shared_->fail_remaining--;
      return false;
    }
    for (int i = 0; i < frames; ++i) {
      out[i] = static_cast<int16_t>(near[i] / 2);
    }
    return true;
  }

private:
  std::shared_ptr<FakeAecShared> shared_;
};

struct Harness
{
  AudioConfig config;
  std::shared_ptr<FakeIoShared> io = std::make_shared<FakeIoShared>();
  std::shared_ptr<FakeCodecShared> codec = std::make_shared<FakeCodecShared>();
  std::shared_ptr<FakeAecShared> aec = std::make_shared<FakeAecShared>();
  int64_t now_ns = 1'000'000'000LL;

  AudioPipelineDependencies dependencies()
  {
    AudioPipelineDependencies deps;
    auto io_shared = io;
    auto codec_shared = codec;
    auto aec_shared = aec;
    int64_t * now = &now_ns;
    deps.create_io = [io_shared]() {
        return std::make_unique<FakeAudioIo>(io_shared);
      };
    deps.create_codec = [codec_shared](
      const AudioConfig &, std::string & error) -> std::unique_ptr<AudioCodec> {
        if (codec_shared->create_fails) {
          error = "fake codec missing";
          return nullptr;
        }
        return std::make_unique<FakeAudioCodec>(codec_shared);
      };
    deps.create_aec = [aec_shared](
      const AudioConfig &, std::string & error) -> std::unique_ptr<EchoCanceller> {
        if (aec_shared->create_fails) {
          error = aec_shared->create_error;
          return nullptr;
        }
        return std::make_unique<FakeEchoCanceller>(aec_shared);
      };
    deps.now_fn = [now]() {return *now;};
    return deps;
  }

  std::unique_ptr<AudioPipeline> make()
  {
    return std::make_unique<AudioPipeline>(config, dependencies());
  }
};

TEST(AudioPipelineTest, OpensPrimaryDeviceAndEncodesRobotAudioByDefault)
{
  Harness harness;
  harness.io->capture_left = 1000;
  harness.io->capture_right = 3000;
  auto pipeline = harness.make();
  std::string error;
  ASSERT_TRUE(pipeline->open(error)) << error;
  EXPECT_EQ(harness.io->open_count, 1);
  EXPECT_EQ(
    harness.io->opened_devices, std::vector<std::string>({"hw:0,0"}));
  EXPECT_EQ(harness.io->prefill_calls, 1);
  EXPECT_EQ(harness.io->prefill_frames, 960);
  EXPECT_EQ(harness.io->prefill_periods, 4);
  EXPECT_EQ(harness.io->start_playback_calls, 1);
  EXPECT_EQ(harness.io->start_capture_calls, 1);
  ASSERT_EQ(harness.io->volume_history.size(), 1u);
  EXPECT_EQ(harness.io->volume_history[0], 192);
  ASSERT_EQ(harness.io->mute_history.size(), 1u);
  EXPECT_FALSE(harness.io->mute_history[0]);
  ASSERT_EQ(harness.io->gain_history.size(), 1u);
  EXPECT_EQ(harness.io->gain_history[0], 3);

  pipeline->process_period();
  const AudioStatus status = pipeline->status();
  EXPECT_TRUE(status.enabled);
  EXPECT_TRUE(status.available);
  EXPECT_TRUE(status.open);
  EXPECT_FALSE(status.running);
  EXPECT_FALSE(status.degraded);
  EXPECT_TRUE(status.aec_available);
  EXPECT_EQ(status.device, "hw:0,0");
  EXPECT_FALSE(status.fallback_active);
  EXPECT_TRUE(status.ptt_mode);
  EXPECT_FALSE(status.ptt_active);
  EXPECT_FALSE(status.mic_muted);
  EXPECT_FALSE(status.speaker_muted);
  EXPECT_FALSE(status.playback_active);
  EXPECT_DOUBLE_EQ(status.volume, 1.0);
  EXPECT_EQ(status.periods_processed, 1u);
  EXPECT_EQ(status.capture_blocks, 1u);
  EXPECT_EQ(status.playback_blocks, 1u);
  EXPECT_EQ(status.playback_silence_blocks, 1u);
  EXPECT_EQ(status.playback_remote_blocks, 0u);
  EXPECT_EQ(status.aec_blocks, 1u);
  EXPECT_EQ(status.encoded_packets, 1u);
  EXPECT_EQ(status.encoded_bytes, 80u);
  EXPECT_EQ(status.encoded_packets_in_queue, 1u);
  ASSERT_EQ(harness.codec->encoded_inputs.size(), 1u);
  ASSERT_EQ(harness.codec->encoded_inputs[0].size(), 960u);
  // Stereo downmix (1000 + 3000) / 2 = 2000, then the fake AEC halves it.
  EXPECT_EQ(harness.codec->encoded_inputs[0][0], 1000);
  EXPECT_EQ(harness.aec->process_calls, 2);
  EXPECT_EQ(harness.aec->frames_seen, 960);
  EXPECT_EQ(harness.aec->last_near[0], 2000);
  EXPECT_EQ(harness.aec->last_far[0], 0);
  ASSERT_EQ(harness.io->playback_history.size(), 1u);
  EXPECT_EQ(harness.io->playback_history[0][0], 0);
  EncodedAudioPacket packet;
  ASSERT_TRUE(pipeline->take_encoded_packet(packet));
  EXPECT_EQ(packet.data.size(), 80u);
  EXPECT_EQ(packet.sequence, 0u);
  EXPECT_EQ(packet.sample_rate, 48000);
  EXPECT_EQ(packet.sample_count, 960);
  EXPECT_EQ(packet.capture_ts_mono_ns, harness.now_ns);
  EXPECT_FALSE(pipeline->take_encoded_packet(packet));
  pipeline->close();
  EXPECT_FALSE(pipeline->is_open());
  EXPECT_EQ(harness.io->close_count, 1);
  EXPECT_FALSE(pipeline->status().available);
}

TEST(AudioPipelineTest, FallsBackToPlughwAndRecoversWhenDeviceAppears)
{
  Harness fallback;
  fallback.io->fail_devices = {"hw:0,0"};
  auto pipeline = fallback.make();
  std::string error;
  ASSERT_TRUE(pipeline->open(error)) << error;
  EXPECT_EQ(pipeline->status().device, "plughw:0,0");
  EXPECT_TRUE(pipeline->status().fallback_active);
  EXPECT_FALSE(pipeline->status().degraded);
  EXPECT_EQ(fallback.io->open_count, 2);
  pipeline->close();

  Harness absent;
  absent.io->fail_devices = {"hw:0,0", "plughw:0,0"};
  auto missing = absent.make();
  EXPECT_FALSE(missing->open(error));
  EXPECT_NE(error.find("fake open failed"), std::string::npos);
  AudioStatus status = missing->status();
  EXPECT_FALSE(status.available);
  EXPECT_FALSE(status.open);
  EXPECT_FALSE(status.last_error.empty());
  EXPECT_TRUE(status.aec_available);
  // The immediate retry is inside the backoff window.
  missing->process_period();
  EXPECT_FALSE(missing->is_open());
  absent.io->fail_devices.clear();
  absent.now_ns += 1'000'000'000LL;
  missing->process_period();
  EXPECT_TRUE(missing->is_open());
  EXPECT_EQ(missing->status().device, "hw:0,0");
  EXPECT_EQ(missing->status().encoded_packets, 1u);
}

TEST(AudioPipelineTest, ProbesPrimaryEveryThirtySecondsAndHonorsManualHold)
{
  Harness auto_probe;
  auto_probe.io->fail_devices = {"hw:0,0"};
  auto pipeline = auto_probe.make();
  std::string error;
  ASSERT_TRUE(pipeline->open(error)) << error;
  EXPECT_EQ(pipeline->status().device, "plughw:0,0");
  EXPECT_TRUE(pipeline->status().fallback_active);
  auto_probe.io->fail_devices.clear();
  auto_probe.now_ns += 29'000'000'000LL;
  pipeline->process_period();
  EXPECT_EQ(pipeline->status().device, "plughw:0,0");
  auto_probe.now_ns += 1'000'000'000LL;
  pipeline->process_period();
  EXPECT_EQ(pipeline->status().device, "hw:0,0");
  EXPECT_FALSE(pipeline->status().fallback_active);
  pipeline->close();

  Harness manual;
  manual.io->fail_devices = {"hw:0,0"};
  auto held = manual.make();
  ASSERT_TRUE(held->open(error)) << error;
  EXPECT_EQ(held->status().device, "plughw:0,0");
  EXPECT_TRUE(held->apply_manual_action("hold", error)) << error;
  manual.io->fail_devices.clear();
  manual.now_ns += 120'000'000'000LL;
  held->process_period();
  EXPECT_EQ(held->status().device, "plughw:0,0");
  EXPECT_TRUE(held->status().fallback_active);
  EXPECT_TRUE(held->apply_manual_action("retry", error)) << error;
  held->process_period();
  held->process_period();
  EXPECT_EQ(held->status().device, "hw:0,0");
  EXPECT_FALSE(held->status().fallback_active);
  EXPECT_TRUE(held->apply_manual_action("auto", error)) << error;
  held->close();

  Harness released;
  released.io->fail_devices = {"hw:0,0"};
  auto auto_held = released.make();
  ASSERT_TRUE(auto_held->open(error)) << error;
  EXPECT_TRUE(auto_held->apply_manual_action("hold", error)) << error;
  released.io->fail_devices.clear();
  released.now_ns += 60'000'000'000LL;
  auto_held->process_period();
  EXPECT_EQ(auto_held->status().device, "plughw:0,0");
  EXPECT_TRUE(auto_held->apply_manual_action("auto", error)) << error;
  auto_held->process_period();
  released.now_ns += 29'000'000'000LL;
  auto_held->process_period();
  EXPECT_EQ(auto_held->status().device, "plughw:0,0");
  released.now_ns += 1'000'000'000LL;
  auto_held->process_period();
  EXPECT_EQ(auto_held->status().device, "hw:0,0");
  auto_held->close();
}

TEST(AudioPipelineTest, PttGatesBrowserAudioAndFlushesOnRelease)
{
  Harness harness;
  harness.codec->decoded_value = 777;
  auto pipeline = harness.make();
  std::string error;
  ASSERT_TRUE(pipeline->open(error)) << error;
  const uint8_t packet[4] = {1, 2, 3, 4};
  pipeline->push_remote_packet(packet, sizeof(packet));
  EXPECT_EQ(pipeline->status().remote_dropped, 1u);
  pipeline->process_period();
  EXPECT_EQ(harness.codec->decode_calls, 0);
  EXPECT_EQ(harness.io->playback_history.back()[0], 0);

  pipeline->set_ptt_active(true);
  pipeline->push_remote_packet(packet, sizeof(packet));
  pipeline->push_remote_packet(packet, sizeof(packet));
  pipeline->process_period();
  EXPECT_EQ(harness.codec->decode_calls, 1);
  EXPECT_EQ(harness.io->playback_history.back()[0], 777);
  EXPECT_EQ(harness.aec->last_far[0], 777);
  AudioStatus status = pipeline->status();
  EXPECT_TRUE(status.ptt_active);
  EXPECT_TRUE(status.playback_active);
  EXPECT_EQ(status.decoded_packets, 1u);
  EXPECT_EQ(status.playback_remote_blocks, 1u);
  EXPECT_EQ(status.remote_packets_in_queue, 1u);
  pipeline->process_period();
  EXPECT_EQ(harness.codec->decode_calls, 2);
  EXPECT_EQ(harness.io->playback_history.back()[0], 777);
  for (int i = 0; i < 5; ++i) {
    pipeline->process_period();
    EXPECT_TRUE(pipeline->status().playback_active);
  }
  pipeline->process_period();
  EXPECT_FALSE(pipeline->status().playback_active);

  pipeline->push_remote_packet(packet, sizeof(packet));
  pipeline->process_period();
  pipeline->push_remote_packet(packet, sizeof(packet));
  pipeline->release_ptt();
  EXPECT_FALSE(pipeline->status().ptt_active);
  EXPECT_EQ(pipeline->status().remote_packets_in_queue, 0u);
  pipeline->process_period();
  EXPECT_EQ(harness.io->playback_history.back()[0], 0);
  EXPECT_FALSE(pipeline->status().playback_active);

  pipeline->set_ptt_mode(false);
  pipeline->push_remote_packet(packet, sizeof(packet));
  pipeline->process_period();
  EXPECT_EQ(harness.io->playback_history.back()[0], 777);
  pipeline->set_speaker_muted(true);
  pipeline->push_remote_packet(packet, sizeof(packet));
  pipeline->process_period();
  EXPECT_EQ(harness.io->playback_history.back()[0], 0);
  EXPECT_FALSE(pipeline->status().playback_active);
}

TEST(AudioPipelineTest, MicMuteStopsEncodingAndDrivesCaptureMute)
{
  Harness harness;
  auto pipeline = harness.make();
  std::string error;
  ASSERT_TRUE(pipeline->open(error)) << error;
  pipeline->set_mic_muted(true);
  pipeline->process_period();
  AudioStatus status = pipeline->status();
  EXPECT_TRUE(status.mic_muted);
  EXPECT_TRUE(status.mic_mute_requested);
  EXPECT_EQ(status.encoded_packets, 0u);
  EXPECT_EQ(status.mic_muted_blocks, 1u);
  EXPECT_TRUE(harness.io->mute_history.back());
  pipeline->set_mic_muted(false);
  pipeline->process_period();
  status = pipeline->status();
  EXPECT_FALSE(status.mic_muted);
  EXPECT_EQ(status.encoded_packets, 1u);
  EXPECT_FALSE(harness.io->mute_history.back());
}

TEST(AudioPipelineTest, AecUnavailableFallsBackToHalfDuplex)
{
  Harness harness;
  harness.aec->create_fails = true;
  harness.codec->decoded_value = 500;
  auto pipeline = harness.make();
  std::string error;
  ASSERT_TRUE(pipeline->open(error)) << error;
  AudioStatus status = pipeline->status();
  EXPECT_TRUE(status.degraded);
  EXPECT_FALSE(status.aec_available);
  EXPECT_EQ(status.aec_error, "aec init failed");
  EXPECT_FALSE(status.mic_muted);
  pipeline->process_period();
  status = pipeline->status();
  EXPECT_EQ(status.encoded_packets, 1u);
  EXPECT_FALSE(status.mic_muted);

  pipeline->set_ptt_active(true);
  const uint8_t packet[4] = {1, 2, 3, 4};
  pipeline->push_remote_packet(packet, sizeof(packet));
  pipeline->process_period();
  status = pipeline->status();
  EXPECT_TRUE(status.playback_active);
  EXPECT_TRUE(status.mic_muted);
  EXPECT_EQ(status.encoded_packets, 1u);
  EXPECT_EQ(status.mic_muted_blocks, 1u);
  EXPECT_TRUE(harness.io->mute_history.back());
  for (int i = 0; i < 5; ++i) {
    pipeline->process_period();
    EXPECT_TRUE(pipeline->status().mic_muted);
  }
  pipeline->process_period();
  status = pipeline->status();
  EXPECT_FALSE(status.playback_active);
  EXPECT_FALSE(status.mic_muted);
  EXPECT_EQ(status.encoded_packets, 2u);
  EXPECT_FALSE(harness.io->mute_history.back());
}

TEST(AudioPipelineTest, AecFailureDegradesToHalfDuplex)
{
  Harness harness;
  harness.config.aec_failure_threshold = 2;
  auto pipeline = harness.make();
  std::string error;
  ASSERT_TRUE(pipeline->open(error)) << error;
  harness.aec->fail_remaining = 10;
  pipeline->process_period();
  AudioStatus status = pipeline->status();
  EXPECT_TRUE(status.aec_available);
  EXPECT_FALSE(status.degraded);
  EXPECT_EQ(status.aec_errors, 1u);
  EXPECT_EQ(status.encoded_packets, 0u);
  pipeline->process_period();
  status = pipeline->status();
  EXPECT_FALSE(status.aec_available);
  EXPECT_TRUE(status.degraded);
  EXPECT_EQ(status.aec_disabled_events, 1u);
  EXPECT_EQ(status.aec_error, "aec_process_failed");
  EXPECT_EQ(status.encoded_packets, 0u);
  const int calls = harness.aec->process_calls;
  EXPECT_EQ(calls, 2);
  pipeline->process_period();
  status = pipeline->status();
  EXPECT_EQ(harness.aec->process_calls, calls);
  EXPECT_EQ(status.encoded_packets, 1u);
  EXPECT_EQ(harness.codec->encoded_inputs.back()[0], 1000);
}

TEST(AudioPipelineTest, XrunsRecoverAndRestartStreams)
{
  Harness harness;
  auto pipeline = harness.make();
  std::string error;
  ASSERT_TRUE(pipeline->open(error)) << error;
  harness.io->read_results.push_back(AudioIoResult::kXrun);
  pipeline->process_period();
  AudioStatus status = pipeline->status();
  EXPECT_EQ(status.capture_xruns, 1u);
  EXPECT_EQ(status.recoveries, 1u);
  EXPECT_EQ(status.recover_failures, 0u);
  EXPECT_EQ(harness.io->recover_capture_calls, 1);
  EXPECT_EQ(harness.io->start_capture_calls, 2);
  EXPECT_EQ(status.encoded_packets, 0u);
  pipeline->process_period();
  EXPECT_EQ(pipeline->status().encoded_packets, 1u);
  harness.io->write_results.push_back(AudioIoResult::kXrun);
  pipeline->process_period();
  status = pipeline->status();
  EXPECT_EQ(status.playback_xruns, 1u);
  EXPECT_EQ(status.recoveries, 2u);
  EXPECT_EQ(harness.io->recover_playback_calls, 1);
  EXPECT_EQ(harness.io->prefill_calls, 2);
  EXPECT_EQ(harness.io->start_playback_calls, 2);
  EXPECT_EQ(status.encoded_packets, 1u);
  pipeline->process_period();
  EXPECT_EQ(pipeline->status().encoded_packets, 2u);
  EXPECT_EQ(pipeline->status().reopen_failures, 0u);
}

TEST(AudioPipelineTest, ConsecutiveRecoverFailuresReopenThePcm)
{
  Harness harness;
  harness.config.max_consecutive_failures = 2;
  auto pipeline = harness.make();
  std::string error;
  ASSERT_TRUE(pipeline->open(error)) << error;
  harness.io->recover_failures_remaining = 5;
  harness.io->read_results.push_back(AudioIoResult::kXrun);
  pipeline->process_period();
  EXPECT_EQ(pipeline->status().recover_failures, 1u);
  EXPECT_EQ(pipeline->status().reopens, 0u);
  EXPECT_EQ(harness.io->close_count, 0);
  harness.io->read_results.push_back(AudioIoResult::kXrun);
  pipeline->process_period();
  AudioStatus status = pipeline->status();
  EXPECT_EQ(status.recover_failures, 2u);
  EXPECT_EQ(status.reopens, 1u);
  EXPECT_EQ(harness.io->close_count, 1);
  EXPECT_EQ(harness.io->open_count, 2);
  EXPECT_TRUE(status.available);
  EXPECT_TRUE(status.open);
  pipeline->process_period();
  EXPECT_EQ(pipeline->status().encoded_packets, 1u);

  harness.io->recover_failures_remaining = 5;
  harness.io->fail_open = true;
  harness.io->read_results.push_back(AudioIoResult::kXrun);
  pipeline->process_period();
  harness.io->read_results.push_back(AudioIoResult::kXrun);
  pipeline->process_period();
  status = pipeline->status();
  EXPECT_EQ(status.reopen_failures, 1u);
  EXPECT_FALSE(status.available);
  EXPECT_FALSE(status.open);
  const int opens = harness.io->open_count;
  pipeline->process_period();
  EXPECT_EQ(harness.io->open_count, opens);
  harness.io->fail_open = false;
  harness.now_ns += 1'000'000'000LL;
  pipeline->process_period();
  EXPECT_TRUE(pipeline->is_open());
  EXPECT_TRUE(pipeline->status().available);
  EXPECT_EQ(pipeline->status().reopens, 2u);
}

TEST(AudioPipelineTest, VolumeAndAudioControlApplyAndReport)
{
  Harness harness;
  auto pipeline = harness.make();
  std::string error;
  ASSERT_TRUE(pipeline->open(error)) << error;
  ASSERT_TRUE(pipeline->set_volume(0.4, error)) << error;
  pipeline->process_period();
  AudioStatus status = pipeline->status();
  EXPECT_DOUBLE_EQ(status.volume, 0.4);
  EXPECT_EQ(status.volume_raw, 176);
  ASSERT_GE(harness.io->volume_history.size(), 2u);
  EXPECT_EQ(harness.io->volume_history.back(), 176);
  EXPECT_FALSE(pipeline->set_volume(1.5, error));
  EXPECT_EQ(error, "volume out of range");
  pipeline->process_period();
  EXPECT_DOUBLE_EQ(pipeline->status().volume, 0.4);

  AudioControlRequest request;
  request.has_ptt_mode = true;
  request.ptt_mode = false;
  request.has_ptt_active = true;
  request.ptt_active = true;
  request.has_mic_muted = true;
  request.mic_muted = true;
  request.has_speaker_muted = true;
  request.speaker_muted = true;
  request.has_volume = true;
  request.volume = 0.5;
  ASSERT_TRUE(pipeline->apply_audio_control(request, error)) << error;
  status = pipeline->status();
  EXPECT_FALSE(status.ptt_mode);
  EXPECT_TRUE(status.ptt_active);
  EXPECT_TRUE(status.mic_mute_requested);
  EXPECT_TRUE(status.speaker_muted);
  EXPECT_DOUBLE_EQ(status.volume, 0.5);

  AudioControlRequest invalid;
  invalid.has_ptt_active = true;
  invalid.ptt_active = false;
  invalid.has_volume = true;
  invalid.volume = 2.0;
  EXPECT_FALSE(pipeline->apply_audio_control(invalid, error));
  EXPECT_EQ(error, "volume out of range");
  EXPECT_TRUE(pipeline->status().ptt_active);
  AudioControlRequest empty;
  EXPECT_FALSE(pipeline->apply_audio_control(empty, error));
  EXPECT_EQ(error, "no_audio_fields");

  Harness disabled;
  disabled.config.enabled = false;
  auto off = disabled.make();
  std::string off_error;
  EXPECT_FALSE(off->open(off_error));
  EXPECT_EQ(off_error, "audio_disabled");
  AudioControlRequest ptt;
  ptt.has_ptt_active = true;
  ptt.ptt_active = true;
  EXPECT_FALSE(off->apply_audio_control(ptt, off_error));
  EXPECT_EQ(off_error, "audio_disabled");
  const AudioStatus off_status = off->status();
  EXPECT_FALSE(off_status.enabled);
  EXPECT_FALSE(off_status.available);
  EXPECT_FALSE(off_status.degraded);
}

TEST(AudioPipelineTest, RemoteQueueIsBoundedAndKeepsNewestPackets)
{
  Harness harness;
  harness.config.remote_queue_packets = 3;
  auto pipeline = harness.make();
  std::string error;
  ASSERT_TRUE(pipeline->open(error)) << error;
  pipeline->set_ptt_active(true);
  for (uint8_t i = 0; i < 5; ++i) {
    const uint8_t packet[2] = {i, static_cast<uint8_t>(i + 10)};
    pipeline->push_remote_packet(packet, sizeof(packet));
  }
  AudioStatus status = pipeline->status();
  EXPECT_EQ(status.remote_packets_in_queue, 3u);
  EXPECT_EQ(status.remote_dropped, 2u);
  pipeline->process_period();
  ASSERT_EQ(harness.codec->decoded_packets.size(), 1u);
  EXPECT_EQ(harness.codec->decoded_packets[0][0], 2);
  pipeline->process_period();
  ASSERT_EQ(harness.codec->decoded_packets.size(), 2u);
  EXPECT_EQ(harness.codec->decoded_packets[1][0], 3);
  pipeline->process_period();
  ASSERT_EQ(harness.codec->decoded_packets.size(), 3u);
  EXPECT_EQ(harness.codec->decoded_packets[2][0], 4);
  const std::vector<uint8_t> big(5000, 1);
  pipeline->push_remote_packet(big.data(), big.size());
  pipeline->push_remote_packet(nullptr, 0);
  EXPECT_EQ(pipeline->status().remote_dropped, 4u);
}

TEST(AudioPipelineTest, EncodedQueueDropsOldestAndCarriesSequence)
{
  Harness harness;
  harness.config.encoded_queue_packets = 2;
  auto pipeline = harness.make();
  std::string error;
  ASSERT_TRUE(pipeline->open(error)) << error;
  for (int i = 0; i < 4; ++i) {
    pipeline->process_period();
  }
  AudioStatus status = pipeline->status();
  EXPECT_EQ(status.encoded_packets, 4u);
  EXPECT_EQ(status.encoded_bytes, 320u);
  EXPECT_EQ(status.encoded_dropped, 2u);
  EXPECT_EQ(status.encoded_packets_in_queue, 2u);
  EncodedAudioPacket packet;
  ASSERT_TRUE(pipeline->take_encoded_packet(packet));
  EXPECT_EQ(packet.sequence, 2u);
  ASSERT_TRUE(pipeline->take_encoded_packet(packet));
  EXPECT_EQ(packet.sequence, 3u);
  EXPECT_FALSE(pipeline->take_encoded_packet(packet));
  EXPECT_EQ(pipeline->status().encoded_packets_in_queue, 0u);
}

TEST(AudioPipelineTest, WorkerThreadProcessesPeriodsAndStops)
{
  Harness harness;
  auto pipeline = harness.make();
  std::string error;
  ASSERT_TRUE(pipeline->open(error)) << error;
  pipeline->start();
  EXPECT_TRUE(pipeline->running());
  for (int i = 0; i < 100 && pipeline->status().periods_processed < 2; ++i) {
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  pipeline->stop();
  EXPECT_FALSE(pipeline->running());
  EXPECT_GE(pipeline->status().periods_processed, 2u);
  pipeline->close();
}
}  // namespace
