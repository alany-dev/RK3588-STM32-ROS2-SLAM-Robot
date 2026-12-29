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
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
// AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
// THE SOFTWARE.
#include <gtest/gtest.h>

#include <memory>
#include <string>

#include "encode_test_support.hpp"
#include "robot_webrtc/av/encode/video_encoder.hpp"
#include "robot_webrtc/features.hpp"

namespace
{
using robot_webrtc::av::FrameLease;
using robot_webrtc::av::VideoAccessUnit;
using robot_webrtc::av::VideoEncoder;
using robot_webrtc::av::VideoEncoderConfig;
using robot_webrtc::av::make_software_h264_video_encoder;
using robot_webrtc::av::software_h264_encoder_available;
using robot_webrtc::av::test::TestFrameSource;

TEST(X264Encoder, EncodesConstrainedBaselineAccessUnitsWithKeyframeRequests)
{
#if !ROBOT_WEBRTC_HAVE_FFMPEG
  GTEST_SKIP() << "built without FFmpeg libavcodec";
#else
  if (!software_h264_encoder_available()) {
    GTEST_SKIP() << "FFmpeg build lacks libx264";
  }
  std::string error;
  auto encoder = make_software_h264_video_encoder(error);
  ASSERT_TRUE(encoder != nullptr) << error;
  EXPECT_STREQ(encoder->name(), "x264");

  VideoEncoderConfig config;
  config.width = static_cast<int>(TestFrameSource::kWidth);
  config.height = static_cast<int>(TestFrameSource::kHeight);
  config.fps = 15;
  config.bitrate_bps = 1'500'000;
  config.gop_frames = 15;
  ASSERT_TRUE(encoder->open(config, error)) << error;
  EXPECT_TRUE(encoder->is_open());

  TestFrameSource source(4);
  FrameLease frame = source.acquire(1'000'000);
  ASSERT_TRUE(encoder->putFrame(frame, error)) << error;
  VideoAccessUnit unit;
  ASSERT_TRUE(encoder->pollAccessUnit(unit));
  EXPECT_TRUE(unit.keyframe);
  EXPECT_FALSE(unit.data.empty());
  // Annex-B start code at the beginning of the access unit.
  EXPECT_EQ(unit.data[0], 0u);
  EXPECT_EQ(unit.data[1], 0u);
  EXPECT_TRUE(unit.data[2] == 1u ||
    (unit.data.size() > 3 && unit.data[2] == 0u && unit.data[3] == 1u));

  FrameLease second = source.acquire(1'066'000'000);
  ASSERT_TRUE(encoder->putFrame(second, error)) << error;
  ASSERT_TRUE(encoder->pollAccessUnit(unit));
  EXPECT_FALSE(unit.keyframe);

  encoder->requestKeyframe();
  FrameLease third = source.acquire(2'132'000'000);
  ASSERT_TRUE(encoder->putFrame(third, error)) << error;
  ASSERT_TRUE(encoder->pollAccessUnit(unit));
  EXPECT_TRUE(unit.keyframe);
  EXPECT_GT(encoder->stats().frames_encoded, 0u);
  encoder->close();
  EXPECT_FALSE(encoder->is_open());
#endif
}

TEST(X264Encoder, RejectsInvalidGeometryAndReconfigures)
{
#if !ROBOT_WEBRTC_HAVE_FFMPEG
  GTEST_SKIP() << "built without FFmpeg libavcodec";
#else
  if (!software_h264_encoder_available()) {
    GTEST_SKIP() << "FFmpeg build lacks libx264";
  }
  std::string error;
  auto encoder = make_software_h264_video_encoder(error);
  ASSERT_TRUE(encoder != nullptr) << error;
  VideoEncoderConfig bad;
  bad.width = 63;
  bad.height = 48;
  EXPECT_FALSE(encoder->open(bad, error));
  EXPECT_FALSE(error.empty());

  VideoEncoderConfig good;
  good.width = 64;
  good.height = 48;
  good.fps = 15;
  good.bitrate_bps = 1'500'000;
  good.gop_frames = 15;
  ASSERT_TRUE(encoder->open(good, error)) << error;
  good.bitrate_bps = 2'000'000;
  EXPECT_TRUE(encoder->reconfigure(good, error)) << error;
  EXPECT_EQ(encoder->stats().reconfigures, 1u);
  encoder->close();
#endif
}
}  // namespace
