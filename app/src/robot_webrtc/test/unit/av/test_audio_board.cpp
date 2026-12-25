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
#include <cmath>
#include <cinttypes>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "robot_webrtc/av/audio/audio_codec.hpp"
#include "robot_webrtc/av/audio/audio_pipeline.hpp"

namespace
{
using robot_webrtc::av::AudioConfig;
using robot_webrtc::av::AudioPipeline;
using robot_webrtc::av::AudioStatus;
using robot_webrtc::av::EncodedAudioPacket;
using robot_webrtc::av::board_audio_dependencies;
using robot_webrtc::av::create_opus_audio_codec;

std::string read_rss()
{
  std::ifstream status("/proc/self/status");
  std::string line;
  while (std::getline(status, line)) {
    if (line.rfind("VmRSS:", 0) == 0) {
      return line;
    }
  }
  return std::string();
}

std::vector<uint8_t> make_tone_packet(const AudioConfig & config, int index)
{
  std::string error;
  auto codec = create_opus_audio_codec(config, error);
  if (!codec) {
    return std::vector<uint8_t>();
  }
  std::vector<int16_t> pcm(static_cast<size_t>(config.period_frames), 0);
  for (int i = 0; i < config.period_frames; ++i) {
    const double t = static_cast<double>(index * config.period_frames + i) /
      static_cast<double>(config.sample_rate);
    const double sample = 0.1 * std::sin(2.0 * M_PI * 440.0 * t);
    pcm[static_cast<size_t>(i)] = static_cast<int16_t>(sample * 32767.0);
  }
  std::vector<uint8_t> packet;
  if (codec->encode(pcm.data(), config.period_frames, packet) <= 0) {
    return std::vector<uint8_t>();
  }
  return packet;
}

// Board soak: real hw:0,0 ALSA, Opus and WebRTC APM for the requested
// duration. The broken speaker connector means this is a stream/stability
// run only: no audible output is validated. Set ROBOT_WEBRTC_AUDIO_SOAK_SECONDS
// to enable it (600 for the ticket 10 10-minute acceptance soak).
TEST(AudioBoardSoak, FullDuplexWithPttWindows)
{
  const char * soak_env = std::getenv("ROBOT_WEBRTC_AUDIO_SOAK_SECONDS");
  if (soak_env == nullptr || std::atoi(soak_env) <= 0) {
    GTEST_SKIP() <<
      "set ROBOT_WEBRTC_AUDIO_SOAK_SECONDS to run the board audio soak";
  }
  const int seconds = std::atoi(soak_env);
  const AudioConfig config;
  std::string error;
  auto pipeline = std::make_unique<AudioPipeline>(
    config, board_audio_dependencies());
  ASSERT_TRUE(pipeline->open(error)) << error;
  const AudioStatus opened = pipeline->status();
  std::printf(
    "audio soak open: device=%s fallback=%s aec=%s degraded=%s period_ms=%d "
    "buffer_ms=%d rss=%s\n",
    opened.device.c_str(), opened.fallback_active ? "true" : "false",
    opened.aec_available ? "true" : "false",
    opened.degraded ? "true" : "false", opened.period_ms, opened.buffer_ms,
    read_rss().c_str());
  ASSERT_TRUE(opened.available);
  ASSERT_EQ(opened.device, "hw:0,0");
  ASSERT_TRUE(opened.aec_available) << opened.aec_error;
  ASSERT_FALSE(opened.degraded);
  const std::vector<uint8_t> remote_packet = make_tone_packet(config, 0);
  ASSERT_FALSE(remote_packet.empty());
  const std::string rss_before = read_rss();
  pipeline->start();

  const auto start = std::chrono::steady_clock::now();
  auto next_push = start;
  auto next_report = start + std::chrono::seconds(30);
  uint64_t taken = 0;
  uint64_t taken_bytes = 0;
  uint64_t min_bytes = 1ULL << 30;
  uint64_t max_bytes = 0;
  bool ptt = false;
  while (true) {
    const auto now = std::chrono::steady_clock::now();
    const double elapsed =
      std::chrono::duration<double>(now - start).count();
    if (elapsed >= static_cast<double>(seconds)) {
      break;
    }
    // Five seconds PTT held, five seconds released: exercises the browser ->
    // robot gate and the robot -> browser direction running in parallel.
    const bool want_ptt = (static_cast<int>(elapsed) % 10) < 5;
    if (want_ptt != ptt) {
      ptt = want_ptt;
      pipeline->set_ptt_active(ptt);
    }
    if (now >= next_push) {
      if (ptt) {
        pipeline->push_remote_packet(
          remote_packet.data(), remote_packet.size());
      }
      next_push += std::chrono::milliseconds(20);
      if (next_push < now) {
        next_push = now + std::chrono::milliseconds(20);
      }
    }
    EncodedAudioPacket packet;
    while (pipeline->take_encoded_packet(packet)) {
      ++taken;
      taken_bytes += packet.data.size();
      min_bytes = std::min<uint64_t>(min_bytes, packet.data.size());
      max_bytes = std::max<uint64_t>(max_bytes, packet.data.size());
    }
    if (now >= next_report) {
      const AudioStatus status = pipeline->status();
      std::printf(
        "t=%.0fs available=%d degraded=%d periods=%" PRIu64 " cap_xruns=%" PRIu64 " "
        "play_xruns=%" PRIu64 " recoveries=%" PRIu64 " recover_fail=%" PRIu64 " "
        "reopens=%" PRIu64 " "
        "enc_pkts=%" PRIu64 " enc_bytes=%" PRIu64 " enc_err=%" PRIu64 " dec_pkts=%" PRIu64 " "
        "dec_err=%" PRIu64 " remote_drop=%" PRIu64 " mic_muted_blocks=%" PRIu64 " "
        "aec_blocks=%" PRIu64 " aec_errors=%" PRIu64 " cap_timeouts=%" PRIu64 " "
        "play_timeouts=%" PRIu64 " io_errors=%" PRIu64 " cap_code=%d play_code=%d rss=%s\n",
        elapsed, status.available ? 1 : 0, status.degraded ? 1 : 0,
        static_cast<uint64_t>(status.periods_processed),
        static_cast<uint64_t>(status.capture_xruns),
        static_cast<uint64_t>(status.playback_xruns),
        static_cast<uint64_t>(status.recoveries),
        static_cast<uint64_t>(status.recover_failures),
        static_cast<uint64_t>(status.reopens),
        static_cast<uint64_t>(status.encoded_packets),
        static_cast<uint64_t>(status.encoded_bytes),
        static_cast<uint64_t>(status.encode_errors),
        static_cast<uint64_t>(status.decoded_packets),
        static_cast<uint64_t>(status.decode_errors),
        static_cast<uint64_t>(status.remote_dropped),
        static_cast<uint64_t>(status.mic_muted_blocks),
        static_cast<uint64_t>(status.aec_blocks),
        static_cast<uint64_t>(status.aec_errors),
        static_cast<uint64_t>(status.capture_timeouts),
        static_cast<uint64_t>(status.playback_timeouts),
        static_cast<uint64_t>(status.io_errors),
        status.last_capture_xrun_code, status.last_playback_xrun_code,
        read_rss().c_str());
      next_report += std::chrono::seconds(30);
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  pipeline->stop();
  const AudioStatus end = pipeline->status();
  const std::string rss_after = read_rss();
  pipeline->close();
  const double average =
    taken == 0 ? 0.0 : static_cast<double>(taken_bytes) / taken;
  std::printf(
    "audio soak summary: seconds=%d periods=%" PRIu64 " cap_xruns=%" PRIu64 " "
    "play_xruns=%" PRIu64 " recoveries=%" PRIu64 " recover_failures=%" PRIu64 " "
    "reopens=%" PRIu64 " "
    "reopen_failures=%" PRIu64 " encoded_packets=%" PRIu64 " encoded_bytes=%" PRIu64 " "
    "encoded_errors=%" PRIu64 " decoded_packets=%" PRIu64 " decode_errors=%" PRIu64 " "
    "remote_dropped=%" PRIu64 " mic_muted_blocks=%" PRIu64 " aec_blocks=%" PRIu64 " "
    "aec_errors=%" PRIu64 " cap_timeouts=%" PRIu64 " play_timeouts=%" PRIu64 " "
    "io_errors=%" PRIu64 " taken=%" PRIu64 " taken_bytes=%" PRIu64 " taken_min=%" PRIu64 " "
    "taken_max=%" PRIu64 " taken_avg=%.2f rss_before=%s rss_after=%s\n",
    seconds, static_cast<uint64_t>(end.periods_processed),
    static_cast<uint64_t>(end.capture_xruns),
    static_cast<uint64_t>(end.playback_xruns),
    static_cast<uint64_t>(end.recoveries),
    static_cast<uint64_t>(end.recover_failures),
    static_cast<uint64_t>(end.reopens),
    static_cast<uint64_t>(end.reopen_failures),
    static_cast<uint64_t>(end.encoded_packets),
    static_cast<uint64_t>(end.encoded_bytes),
    static_cast<uint64_t>(end.encode_errors),
    static_cast<uint64_t>(end.decoded_packets),
    static_cast<uint64_t>(end.decode_errors),
    static_cast<uint64_t>(end.remote_dropped),
    static_cast<uint64_t>(end.mic_muted_blocks),
    static_cast<uint64_t>(end.aec_blocks),
    static_cast<uint64_t>(end.aec_errors),
    static_cast<uint64_t>(end.capture_timeouts),
    static_cast<uint64_t>(end.playback_timeouts),
    static_cast<uint64_t>(end.io_errors),
    static_cast<uint64_t>(taken),
    static_cast<uint64_t>(taken_bytes),
    static_cast<uint64_t>(taken == 0 ? 0 : min_bytes),
    static_cast<uint64_t>(taken == 0 ? 0 : max_bytes), average,
    rss_before.c_str(), rss_after.c_str());
  EXPECT_TRUE(end.available);
  EXPECT_TRUE(end.aec_available);
  EXPECT_FALSE(end.degraded);
  EXPECT_EQ(end.recover_failures, 0u);
  EXPECT_EQ(end.reopen_failures, 0u);
  EXPECT_EQ(end.encode_errors, 0u);
  EXPECT_EQ(end.decode_errors, 0u);
  EXPECT_EQ(end.aec_errors, 0u);
  EXPECT_GT(end.periods_processed, static_cast<uint64_t>(seconds * 40));
  EXPECT_GT(end.encoded_packets, 0u);
  EXPECT_GT(end.decoded_packets, 0u);
  EXPECT_GT(end.aec_blocks, 0u);
  EXPECT_GT(taken, 0u);
  if (taken > 0) {
    EXPECT_GT(min_bytes, 0u);
    EXPECT_LE(max_bytes, static_cast<uint64_t>(config.max_packet_bytes));
  }
}
}  // namespace
