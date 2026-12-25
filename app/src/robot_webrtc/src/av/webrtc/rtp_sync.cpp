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
#include "robot_webrtc/av/webrtc/rtp_sync.hpp"

namespace robot_webrtc::av
{
namespace
{
constexpr int64_t kNtpUnixEpochOffsetSeconds = 2'208'988'800LL;
constexpr int64_t kNanosPerSecond = 1'000'000'000LL;
}  // namespace

uint32_t rtp_timestamp_from_capture_mono_ns(
  int64_t capture_ts_mono_ns, uint32_t clock_rate)
{
  if (capture_ts_mono_ns <= 0 || clock_rate == 0) {
    return 0;
  }
  const int64_t seconds = capture_ts_mono_ns / kNanosPerSecond;
  const int64_t remainder = capture_ts_mono_ns % kNanosPerSecond;
  const uint64_t ticks =
    static_cast<uint64_t>(seconds) * clock_rate +
    static_cast<uint64_t>(remainder) * clock_rate /
    static_cast<uint64_t>(kNanosPerSecond);
  return static_cast<uint32_t>(ticks & 0xFFFFFFFFULL);
}

uint32_t video_rtp_timestamp_from_capture_mono_ns(int64_t capture_ts_mono_ns)
{
  return rtp_timestamp_from_capture_mono_ns(
    capture_ts_mono_ns, kRtpVideoClockRate);
}

uint32_t audio_rtp_timestamp_from_capture_mono_ns(int64_t capture_ts_mono_ns)
{
  return rtp_timestamp_from_capture_mono_ns(
    capture_ts_mono_ns, kRtpAudioClockRate);
}

int64_t monotonic_ns_from_rtp_timestamp(
  uint32_t rtp_timestamp, uint32_t reference_rtp, int64_t reference_mono_ns,
  uint32_t clock_rate)
{
  if (clock_rate == 0) {
    return reference_mono_ns;
  }
  const int32_t delta =
    static_cast<int32_t>(rtp_timestamp - reference_rtp);
  const int64_t delta_ns =
    static_cast<int64_t>(delta) * kNanosPerSecond /
    static_cast<int64_t>(clock_rate);
  return reference_mono_ns + delta_ns;
}

uint64_t ntp64_from_wall_ns(int64_t wall_ns)
{
  int64_t seconds = wall_ns / kNanosPerSecond;
  int64_t remainder = wall_ns % kNanosPerSecond;
  if (remainder < 0) {
    remainder += kNanosPerSecond;
    --seconds;
  }
  const int64_t ntp_seconds = seconds + kNtpUnixEpochOffsetSeconds;
  const uint64_t fraction = static_cast<uint64_t>(
    remainder * (static_cast<int64_t>(1) << 32) / kNanosPerSecond);
  return (static_cast<uint64_t>(ntp_seconds) << 32) |
         (fraction & 0xFFFFFFFFULL);
}

uint64_t ntp64_from_monotonic_ns(int64_t mono_ns, int64_t wall_offset_ns)
{
  return ntp64_from_wall_ns(mono_ns + wall_offset_ns);
}
}  // namespace robot_webrtc::av
