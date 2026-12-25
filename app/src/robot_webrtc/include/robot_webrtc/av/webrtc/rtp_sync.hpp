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

namespace robot_webrtc::av
{
// Shared A/V timeline helpers. Both the H.264 video track (90 kHz) and the
// Opus audio track (48 kHz) derive RTP timestamps from the same CLOCK_MONOTONIC
// capture time; RTCP sender reports translate the last RTP timestamp back to
// the capture wall-clock time so the browser can align the two tracks.
constexpr uint32_t kRtpVideoClockRate = 90'000;
constexpr uint32_t kRtpAudioClockRate = 48'000;

// rtp = (capture_mono_ns * clock_rate / 1e9) mod 2^32.
uint32_t rtp_timestamp_from_capture_mono_ns(
  int64_t capture_ts_mono_ns, uint32_t clock_rate);
uint32_t video_rtp_timestamp_from_capture_mono_ns(int64_t capture_ts_mono_ns);
uint32_t audio_rtp_timestamp_from_capture_mono_ns(int64_t capture_ts_mono_ns);

// Unwrap an RTP timestamp against a nearby (reference_rtp, reference_mono_ns)
// pair on the same clock and return the corresponding CLOCK_MONOTONIC time.
int64_t monotonic_ns_from_rtp_timestamp(
  uint32_t rtp_timestamp, uint32_t reference_rtp, int64_t reference_mono_ns,
  uint32_t clock_rate);

// 64-bit NTP timestamp (seconds since 1900 in the high 32 bits, fraction in the
// low 32 bits) for a CLOCK_MONOTONIC timestamp plus the realtime - monotonic
// wall-clock offset.
uint64_t ntp64_from_wall_ns(int64_t wall_ns);
uint64_t ntp64_from_monotonic_ns(int64_t mono_ns, int64_t wall_offset_ns);
}  // namespace robot_webrtc::av
