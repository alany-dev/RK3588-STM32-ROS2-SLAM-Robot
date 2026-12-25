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

#include <cstdint>

#include "robot_webrtc/av/webrtc/rtp_sync.hpp"

namespace
{
using robot_webrtc::av::audio_rtp_timestamp_from_capture_mono_ns;
using robot_webrtc::av::kRtpAudioClockRate;
using robot_webrtc::av::kRtpVideoClockRate;
using robot_webrtc::av::monotonic_ns_from_rtp_timestamp;
using robot_webrtc::av::ntp64_from_monotonic_ns;
using robot_webrtc::av::ntp64_from_wall_ns;
using robot_webrtc::av::video_rtp_timestamp_from_capture_mono_ns;

TEST(RtpSyncTest, VideoAndAudioTimestampsShareTheCaptureMonotonicClock)
{
  const int64_t capture_ns = 10'500'000'000LL;
  EXPECT_EQ(video_rtp_timestamp_from_capture_mono_ns(capture_ns), 945'000u);
  // 10.5 s * 48 kHz = 504000 ticks.
  EXPECT_EQ(audio_rtp_timestamp_from_capture_mono_ns(capture_ns), 504'000u);
  // 20 ms of audio at 48 kHz = 960 ticks; 33.3 ms of video = 3000 ticks.
  EXPECT_EQ(
    audio_rtp_timestamp_from_capture_mono_ns(capture_ns + 20'000'000LL) -
    audio_rtp_timestamp_from_capture_mono_ns(capture_ns),
    960u);
  EXPECT_EQ(
    video_rtp_timestamp_from_capture_mono_ns(capture_ns + 33'333'333LL) -
    video_rtp_timestamp_from_capture_mono_ns(capture_ns),
    2'999u);
}

TEST(RtpSyncTest, UnwrapsAcrossThe32BitBoundary)
{
  // 2^32 ticks at 90 kHz is ~47721.858 s; start just before that wrap.
  const int64_t video_reference_mono = 47'721'858'000'000LL;
  const uint32_t reference_video =
    video_rtp_timestamp_from_capture_mono_ns(video_reference_mono);
  const uint32_t later_video =
    video_rtp_timestamp_from_capture_mono_ns(
    video_reference_mono + 500'000'000LL);
  EXPECT_LT(later_video, reference_video);  // wrapped
  const int64_t recovered = monotonic_ns_from_rtp_timestamp(
    later_video, reference_video, video_reference_mono, kRtpVideoClockRate);
  EXPECT_NEAR(
    static_cast<double>(recovered - video_reference_mono), 5e8, 12'000.0);

  // 2^32 ticks at 48 kHz is ~89478.485 s.
  const int64_t audio_reference_mono = 89'478'485'000'000LL;
  const uint32_t reference_audio =
    audio_rtp_timestamp_from_capture_mono_ns(audio_reference_mono);
  const uint32_t later_audio =
    audio_rtp_timestamp_from_capture_mono_ns(
    audio_reference_mono + 500'000'000LL);
  EXPECT_LT(later_audio, reference_audio);
  const int64_t recovered_audio = monotonic_ns_from_rtp_timestamp(
    later_audio, reference_audio, audio_reference_mono, kRtpAudioClockRate);
  EXPECT_NEAR(
    static_cast<double>(recovered_audio - audio_reference_mono), 5e8, 21'000.0);
}

TEST(RtpSyncTest, NtpTimestampMapsCaptureWallClock)
{
  const int64_t wall_offset_ns = 1'700'000'000'000'000'000LL;
  // 10 s of monotonic + offset = 1700000010 s Unix = 39089... in NTP seconds.
  const uint64_t ntp = ntp64_from_monotonic_ns(10'000'000'000LL, wall_offset_ns);
  EXPECT_EQ(ntp >> 32, 1'700'000'010ULL + 2'208'988'800ULL);
  EXPECT_EQ(ntp & 0xFFFFFFFFULL, 0ULL);

  const uint64_t half = ntp64_from_wall_ns(
    wall_offset_ns + 10'500'000'000LL);
  EXPECT_EQ(half >> 32, 1'700'000'010ULL + 2'208'988'800ULL);
  EXPECT_EQ(half & 0xFFFFFFFFULL, 1ULL << 31);
}
}  // namespace
