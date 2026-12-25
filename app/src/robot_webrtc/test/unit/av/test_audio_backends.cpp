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
#include <cmath>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "robot_webrtc/av/audio/audio_codec.hpp"
#include "robot_webrtc/av/audio/audio_io.hpp"
#include "robot_webrtc/av/audio/echo_canceller.hpp"
#include "robot_webrtc/features.hpp"

namespace
{
using robot_webrtc::av::AudioConfig;
using robot_webrtc::av::create_alsa_audio_io;
using robot_webrtc::av::create_opus_audio_codec;
using robot_webrtc::av::create_webrtc_echo_canceller;

TEST(AudioBackendsTest, AlsaIoAvailabilityMatchesBuild)
{
  auto io = create_alsa_audio_io();
#if ROBOT_WEBRTC_HAVE_ALSA
  ASSERT_NE(io, nullptr);
  AudioConfig config;
  std::string error;
  // Opening a device that does not exist must fail cleanly with a reason.
  EXPECT_FALSE(
    io->open(config, "dsh_nonexistent_audio_device_xyz", error));
  EXPECT_FALSE(error.empty());
  EXPECT_FALSE(io->is_open());
#else
  EXPECT_EQ(io, nullptr);
#endif
}

TEST(AudioBackendsTest, OpusCodecAvailabilityAndRoundTrip)
{
  AudioConfig config;
  std::string error;
  auto codec = create_opus_audio_codec(config, error);
#if ROBOT_WEBRTC_HAVE_OPUS
  ASSERT_NE(codec, nullptr) << error;
  EXPECT_STREQ(codec->name(), "opus");
  std::vector<int16_t> pcm(960, 0);
  int min_bytes = 1 << 30;
  int max_bytes = 0;
  int total_bytes = 0;
  for (int frame = 0; frame < 50; ++frame) {
    for (int i = 0; i < 960; ++i) {
      const double t =
        static_cast<double>(frame * 960 + i) / static_cast<double>(config.sample_rate);
      const double sample =
        0.2 * std::sin(2.0 * M_PI * 220.0 * t) +
        0.05 * std::sin(2.0 * M_PI * 880.0 * t);
      pcm[static_cast<size_t>(i)] = static_cast<int16_t>(sample * 32767.0);
    }
    std::vector<uint8_t> packet;
    const int bytes = codec->encode(pcm.data(), 960, packet);
    ASSERT_GT(bytes, 0);
    EXPECT_EQ(packet.size(), static_cast<size_t>(bytes));
    min_bytes = std::min(min_bytes, bytes);
    max_bytes = std::max(max_bytes, bytes);
    total_bytes += bytes;
    std::vector<int16_t> decoded(960, 0);
    EXPECT_EQ(
      codec->decode(packet.data(), packet.size(), decoded.data(), 960), 960);
  }
  // Budget from ticket 03: 48-129 B per 20 ms packet, average ~82 B.
  EXPECT_GE(min_bytes, 40);
  EXPECT_LE(max_bytes, 160);
  EXPECT_GE(total_bytes / 50, 40);
  EXPECT_LE(total_bytes / 50, 160);
  std::vector<int16_t> concealed(960, 0);
  EXPECT_EQ(codec->decode(nullptr, 0, concealed.data(), 960), 960);
#else
  EXPECT_EQ(codec, nullptr);
  EXPECT_FALSE(error.empty());
#endif
}

TEST(AudioBackendsTest, WebRtcApmAvailabilityAndStreamProcessing)
{
  AudioConfig config;
  std::string error;
  auto aec = create_webrtc_echo_canceller(config, error);
#if ROBOT_WEBRTC_HAVE_WEBRTC_APM
  ASSERT_NE(aec, nullptr) << error;
  EXPECT_STREQ(aec->name(), "webrtc_apm");
  const int frames = 480;
  std::vector<int16_t> near(frames, 0);
  std::vector<int16_t> far(frames, 0);
  std::vector<int16_t> out(frames, 0);
  // Twenty 10 ms frames: 0.3.1 returns BAD_DATA from the second frame if the
  // stream delay is not set or the far stream is not analyzed each frame.
  for (int frame = 0; frame < 20; ++frame) {
    for (int i = 0; i < frames; ++i) {
      const double t =
        static_cast<double>(frame * frames + i) /
        static_cast<double>(config.sample_rate);
      const double sample = 0.18 * std::sin(2.0 * M_PI * 1000.0 * t);
      far[static_cast<size_t>(i)] = static_cast<int16_t>(sample * 32767.0);
      near[static_cast<size_t>(i)] = static_cast<int16_t>(sample * 8000.0);
      out[static_cast<size_t>(i)] = 0;
    }
    ASSERT_TRUE(
      aec->process(near.data(), far.data(), frames, out.data()))
      << "frame " << frame;
  }
  for (const int16_t sample : out) {
    EXPECT_LE(std::abs(static_cast<int>(sample)), 32767);
  }
#else
  EXPECT_EQ(aec, nullptr);
  EXPECT_FALSE(error.empty());
#endif
}
}  // namespace
