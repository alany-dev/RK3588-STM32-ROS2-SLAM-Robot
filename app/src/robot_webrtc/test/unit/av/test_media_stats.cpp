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

#include "robot_webrtc/av/webrtc/media_stats.hpp"
#include "robot_webrtc/av/webrtc/ai_branch_metrics.hpp"
#include "robot_webrtc/av/perception/perception_processor.hpp"
#include "robot_webrtc/av/perception/perception_stage.hpp"

namespace
{
using robot_webrtc::av::AdaptiveVideoParams;
using robot_webrtc::av::ai_branch_metrics_from_stats;
using robot_webrtc::av::AiBranchMetrics;
using robot_webrtc::av::AudioMediaState;
using robot_webrtc::av::BrowserAudioE2eMetrics;
using robot_webrtc::av::BrowserE2eMetrics;
using robot_webrtc::av::MediaKind;
using robot_webrtc::av::MediaStatsCollector;
using robot_webrtc::av::PerceptionProcessorStats;
using robot_webrtc::av::PerceptionStageStats;
using robot_webrtc::av::RtcpKind;
using robot_webrtc::av::VideoFrameDetail;

VideoFrameDetail make_frame(
  int64_t capture_ns, int64_t eis_done_ns, int64_t encode_submit_ns,
  int64_t encode_done_ns, int64_t send_ns, bool keyframe, size_t bytes,
  uint64_t frame_id = 0, uint32_t rtp_timestamp = 0,
  int64_t send_done_ns = 0)
{
  VideoFrameDetail frame;
  frame.capture_ts_mono_ns = capture_ns;
  frame.eis_done_ts_mono_ns = eis_done_ns;
  frame.encode_submit_ts_mono_ns = encode_submit_ns;
  frame.encode_done_ts_mono_ns = encode_done_ns;
  frame.send_ts_mono_ns = send_ns;
  frame.send_done_ts_mono_ns = send_done_ns;
  frame.keyframe = keyframe;
  frame.bytes = bytes;
  frame.frame_id = frame_id;
  frame.rtp_timestamp = rtp_timestamp;
  return frame;
}

TEST(MediaStatsTest, AggregatesVideoStageLatencies)
{
  MediaStatsCollector collector;
  const int64_t base = 10'000'000'000LL;
  collector.observe_video_frame(make_frame(
    base, base + 10'000'000LL, base + 20'000'000LL,
    base + 50'000'000LL, base + 60'000'000LL, false, 1000));
  collector.observe_video_frame(make_frame(
    base + 1'000'000'000LL, base + 1'030'000'000LL,
    base + 1'040'000'000LL, base + 1'060'000'000LL,
    base + 1'070'000'000LL, true, 2000));
  const auto snapshot = collector.snapshot(base + 2'000'000'000LL);
  EXPECT_EQ(snapshot.window_ms, 5000);
  EXPECT_EQ(snapshot.video.frames, 2u);
  EXPECT_EQ(snapshot.video.keyframes, 1u);
  EXPECT_EQ(snapshot.video.bytes, 3000u);
  EXPECT_EQ(snapshot.video.capture_to_eis.count, 2u);
  EXPECT_NEAR(snapshot.video.capture_to_eis.last_ms, 30.0, 1e-6);
  EXPECT_NEAR(snapshot.video.capture_to_eis.mean_ms, 20.0, 1e-6);
  EXPECT_NEAR(snapshot.video.capture_to_eis.p95_ms, 30.0, 1e-6);
  EXPECT_NEAR(snapshot.video.eis_to_encode.last_ms, 10.0, 1e-6);
  EXPECT_NEAR(snapshot.video.encode.last_ms, 20.0, 1e-6);
  EXPECT_NEAR(snapshot.video.encode_to_send.last_ms, 10.0, 1e-6);
  EXPECT_EQ(snapshot.video.send_queue.count, 2u);
  EXPECT_NEAR(snapshot.video.send_queue.last_ms, 10.0, 1e-6);
  EXPECT_EQ(snapshot.video.send.count, 0u);
}

TEST(MediaStatsTest, KeepsLastThirtyFramesAndMeasuresSendStage)
{
  MediaStatsCollector collector;
  const int64_t base = 10'000'000'000LL;
  for (uint64_t i = 1; i <= 35; ++i) {
    const int64_t t = base + static_cast<int64_t>(i) * 33'333'333LL;
    collector.observe_video_frame(make_frame(
      t, t + 2'000'000LL, t + 3'000'000LL, t + 8'000'000LL,
      t + 9'000'000LL, i == 1, 1000 + i, i, static_cast<uint32_t>(9000 + i),
      t + 9'500'000LL));
  }
  const auto snapshot = collector.snapshot(base + 2'000'000'000LL);
  EXPECT_EQ(snapshot.video.frames, 35u);
  ASSERT_EQ(snapshot.frames.size(), 30u);
  EXPECT_EQ(snapshot.frames.front().frame_id, 6u);
  EXPECT_EQ(snapshot.frames.back().frame_id, 35u);
  EXPECT_EQ(snapshot.frames.back().rtp_timestamp, 9035u);
  EXPECT_EQ(snapshot.frames.back().bytes, 1035u);
  EXPECT_FALSE(snapshot.frames.back().keyframe);
  EXPECT_EQ(snapshot.video.send_queue.count, 35u);
  EXPECT_NEAR(snapshot.video.send_queue.last_ms, 1.0, 1e-6);
  EXPECT_NEAR(snapshot.video.encode_to_send.last_ms, 1.5, 1e-6);
  EXPECT_EQ(snapshot.video.encode_to_send.count, 35u);
  EXPECT_EQ(snapshot.video.send.count, 35u);
  EXPECT_NEAR(snapshot.video.send.last_ms, 0.5, 1e-6);
  EXPECT_NEAR(snapshot.video.send.p95_ms, 0.5, 1e-6);
}

TEST(MediaStatsTest, BrowserE2eSamplesUseRollingWindowPercentiles)
{
  MediaStatsCollector collector;
  const int64_t base = 20'000'000'000LL;
  for (int i = 1; i <= 100; ++i) {
    collector.observe_browser_e2e(static_cast<double>(i), base);
  }
  collector.observe_browser_e2e(-5.0, base);
  collector.observe_browser_e2e(6000.0, base);
  const auto snapshot = collector.snapshot(base + 1'000'000'000LL);
  EXPECT_EQ(snapshot.browser_e2e.e2e.count, 100u);
  EXPECT_NEAR(snapshot.browser_e2e.e2e.p50_ms, 50.0, 1e-6);
  EXPECT_NEAR(snapshot.browser_e2e.e2e.p95_ms, 95.0, 1e-6);
  EXPECT_NEAR(snapshot.browser_e2e.e2e.p99_ms, 99.0, 1e-6);
  EXPECT_NEAR(snapshot.browser_e2e.e2e.last_ms, 100.0, 1e-6);
  // Six seconds later the five-second window has expired.
  const auto expired = collector.snapshot(base + 6'000'000'000LL);
  EXPECT_EQ(expired.browser_e2e.e2e.count, 0u);
}

TEST(MediaStatsTest, BrowserE2eKeepsFullFiveSecondWindowAt240Fps)
{
  MediaStatsCollector collector;
  const int64_t base = 30'000'000'000LL;
  const int64_t period_ns = 1'000'000'000LL / 240;
  for (int i = 0; i < 1200; ++i) {
    collector.observe_browser_e2e(
      50.0 + static_cast<double>(i % 10), base + i * period_ns);
  }
  const int64_t last = base + 1199 * period_ns;
  const auto snapshot = collector.snapshot(last);
  EXPECT_EQ(snapshot.browser_e2e.e2e.count, 1200u);
  EXPECT_DOUBLE_EQ(snapshot.browser_e2e.e2e.last_ms, 59.0);
}

TEST(MediaStatsTest, AiBranchMappingUsesActualWindowCountsAndStages)
{
  PerceptionProcessorStats processor;
  processor.frames_in = 100;
  processor.frames_published = 80;
  processor.frames_dropped_ttl = 3;
  processor.dispatch_wait_ms_count = 90;
  processor.dispatch_wait_ms_p50 = 1.0;
  processor.dispatch_wait_ms_p95 = 2.0;
  processor.dispatch_wait_ms_p99 = 3.0;
  processor.seg_ms_count = 70;
  processor.seg_ms_p50 = 4.0;
  processor.seg_ms_p95 = 5.0;
  processor.seg_ms_p99 = 6.0;
  processor.depth_ms_count = 60;
  processor.depth_ms_p50 = 7.0;
  processor.depth_ms_p95 = 8.0;
  processor.depth_ms_p99 = 9.0;
  processor.postprocess_ms_count = 75;
  processor.postprocess_ms_p50 = 10.0;
  processor.postprocess_ms_p95 = 11.0;
  processor.postprocess_ms_p99 = 12.0;
  processor.track_ms_count = 73;
  processor.track_ms_p50 = 13.0;
  processor.track_ms_p95 = 14.0;
  processor.track_ms_p99 = 15.0;
  processor.fusion_ms_count = 50;
  processor.fusion_ms_p50 = 16.0;
  processor.fusion_ms_p95 = 17.0;
  processor.fusion_ms_p99 = 18.0;
  processor.compensation_ms_count = 71;
  processor.compensation_ms_p50 = 19.0;
  processor.compensation_ms_p95 = 20.0;
  processor.compensation_ms_p99 = 21.0;
  processor.codec_ms_count = 72;
  processor.codec_ms_p50 = 22.0;
  processor.codec_ms_p95 = 23.0;
  processor.codec_ms_p99 = 24.0;
  processor.publish_ms_count = 69;
  processor.publish_ms_p50 = 88.0;
  processor.publish_ms_p95 = 95.0;
  processor.publish_ms_p99 = 101.0;
  PerceptionStageStats stage;
  stage.frames_joined = 85;
  stage.seg_prepare_ms_count = 68;
  stage.seg_prepare_ms_p50 = 1.5;
  stage.seg_prepare_ms_p95 = 2.5;
  stage.seg_prepare_ms_p99 = 3.5;
  stage.seg_run_ms_count = 67;
  stage.seg_run_ms_p50 = 30.0;
  stage.seg_run_ms_p95 = 40.0;
  stage.seg_run_ms_p99 = 50.0;
  stage.depth_prepare_ms_count = 66;
  stage.depth_prepare_ms_p50 = 4.5;
  stage.depth_prepare_ms_p95 = 5.5;
  stage.depth_prepare_ms_p99 = 6.5;
  stage.depth_run_ms_count = 65;
  stage.depth_run_ms_p50 = 35.0;
  stage.depth_run_ms_p95 = 45.0;
  stage.depth_run_ms_p99 = 55.0;
  stage.join_ms_count = 64;
  stage.join_ms_p50 = 70.0;
  stage.join_ms_p95 = 80.0;
  stage.join_ms_p99 = 90.0;
  const AiBranchMetrics ai =
    ai_branch_metrics_from_stats(processor, stage);
  EXPECT_TRUE(ai.available);
  EXPECT_EQ(ai.frames, 80u);
  EXPECT_EQ(ai.frames_dropped_ttl, 3u);
  // Counts come from each accumulator, not lifetime frames_in/joined/published.
  EXPECT_EQ(ai.dispatch_wait.count, 90u);
  EXPECT_EQ(ai.seg_prepare.count, 68u);
  EXPECT_EQ(ai.seg.count, 67u);
  EXPECT_EQ(ai.depth_prepare.count, 66u);
  EXPECT_EQ(ai.depth.count, 65u);
  EXPECT_EQ(ai.join_wait.count, 64u);
  EXPECT_EQ(ai.postprocess.count, 75u);
  EXPECT_EQ(ai.tracking.count, 73u);
  EXPECT_EQ(ai.fusion.count, 50u);
  EXPECT_EQ(ai.compensation.count, 71u);
  EXPECT_EQ(ai.publish.count, 72u);
  EXPECT_EQ(ai.total.count, 69u);
  EXPECT_DOUBLE_EQ(ai.seg.p95_ms, 40.0);
  EXPECT_DOUBLE_EQ(ai.seg.p99_ms, 50.0);
  EXPECT_DOUBLE_EQ(ai.fusion.p95_ms, 17.0);
  EXPECT_DOUBLE_EQ(ai.publish.p95_ms, 23.0);
  EXPECT_DOUBLE_EQ(ai.total.p99_ms, 101.0);
  EXPECT_DOUBLE_EQ(ai.total.last_ms, 0.0);
  EXPECT_DOUBLE_EQ(ai.total.mean_ms, 0.0);
}

TEST(MediaStatsTest, RollingWindowDropsSamplesOlderThanFiveSeconds)
{
  MediaStatsCollector collector;
  const int64_t base = 10'000'000'000LL;
  collector.observe_video_frame(make_frame(
    base, base + 10'000'000LL, base + 20'000'000LL,
    base + 40'000'000LL, base + 50'000'000LL, true, 500));
  // 6 s later the old sample has left the 5 s window.
  const auto expired = collector.snapshot(base + 6'000'000'000LL);
  EXPECT_EQ(expired.video.frames, 1u);
  EXPECT_EQ(expired.video.capture_to_eis.count, 0u);
  EXPECT_EQ(expired.video.encode.count, 0u);
  EXPECT_DOUBLE_EQ(expired.video.encode.mean_ms, 0.0);
  // A fresh sample brings the stage back.
  collector.observe_video_frame(make_frame(
    base + 6'000'000'000LL, base + 6'010'000'000LL,
    base + 6'020'000'000LL, base + 6'060'000'000LL,
    base + 6'070'000'000LL, false, 700));
  const auto fresh = collector.snapshot(base + 6'500'000'000LL);
  EXPECT_EQ(fresh.video.frames, 2u);
  EXPECT_EQ(fresh.video.capture_to_eis.count, 1u);
  EXPECT_NEAR(fresh.video.encode.last_ms, 40.0, 1e-6);
  EXPECT_NEAR(fresh.video.encode.mean_ms, 40.0, 1e-6);
}

TEST(MediaStatsTest, IgnoresMissingStages)
{
  MediaStatsCollector collector;
  collector.observe_video_frame(make_frame(0, 0, 0, 0, 0, false, 0));
  const auto snapshot = collector.snapshot(1'000'000'000LL);
  EXPECT_EQ(snapshot.video.frames, 1u);
  EXPECT_EQ(snapshot.video.capture_to_eis.count, 0u);
  EXPECT_EQ(snapshot.video.encode.count, 0u);
  EXPECT_EQ(snapshot.video.encode_to_send.count, 0u);
}

TEST(MediaStatsTest, CountsRtpRtcpAndAudioObservations)
{
  MediaStatsCollector collector;
  collector.note_rtp_sent(MediaKind::kVideo, 1200);
  collector.note_rtp_sent(MediaKind::kVideo, 900);
  collector.note_rtp_received(MediaKind::kAudio, 80);
  collector.note_rtcp_sent(MediaKind::kVideo, RtcpKind::kSr);
  collector.note_rtcp_received(MediaKind::kVideo, RtcpKind::kNack);
  collector.note_rtcp_received(MediaKind::kVideo, RtcpKind::kPli);
  collector.note_rtcp_received(MediaKind::kAudio, RtcpKind::kRr);
  collector.note_rtcp_report(MediaKind::kAudio, 0.125, 3, 12.5);
  collector.observe_audio_packet(
    1'000'000'000LL, 1'013'000'000LL, 1'020'000'000LL, 82);
  collector.observe_audio_remote_packet(75);
  const auto snapshot = collector.snapshot(2'000'000'000LL);
  EXPECT_EQ(snapshot.video_rtp.packets_sent, 2u);
  EXPECT_EQ(snapshot.video_rtp.bytes_sent, 2100u);
  EXPECT_EQ(snapshot.audio_rtp.packets_received, 1u);
  EXPECT_EQ(snapshot.audio_rtp.bytes_received, 80u);
  EXPECT_EQ(snapshot.video_rtcp.sr_sent, 1u);
  EXPECT_EQ(snapshot.video_rtcp.nack_received, 1u);
  EXPECT_EQ(snapshot.video_rtcp.pli_received, 1u);
  EXPECT_EQ(snapshot.audio_rtcp.rr_received, 1u);
  EXPECT_TRUE(snapshot.audio_rtcp.report_valid);
  EXPECT_NEAR(snapshot.audio_rtcp.last_fraction_lost, 0.125, 1e-9);
  EXPECT_EQ(snapshot.audio_rtcp.last_packets_lost, 3u);
  EXPECT_NEAR(snapshot.audio_rtcp.last_jitter_ms, 12.5, 1e-9);
  EXPECT_EQ(snapshot.audio.packets_encoded, 1u);
  EXPECT_EQ(snapshot.audio.packets_sent, 1u);
  EXPECT_EQ(snapshot.audio.bytes_sent, 82u);
  EXPECT_EQ(snapshot.audio.packets_received, 1u);
  EXPECT_NEAR(snapshot.audio.capture_to_encode.last_ms, 13.0, 1e-6);
  EXPECT_NEAR(snapshot.audio.encode_to_send.last_ms, 7.0, 1e-6);
}

TEST(MediaStatsTest, TracksBrowserE2eAudioAndClockSections)
{
  MediaStatsCollector collector;
  collector.set_clock_offset(123.4, 0.8, 10, 5'000'000'000LL);
  BrowserE2eMetrics e2e;
  e2e.session_id = "op-1";
  e2e.report_count = 3;
  e2e.jitter_buffer_ms = 10.0;
  e2e.decode_ms = 5.0;
  e2e.video_buffer_ms = 20.0;
  e2e.total_playback_ms = 35.0;
  e2e.rtt_ms = 30.0;
  e2e.packet_loss = 0.01;
  e2e.fps = 29.5;
  e2e.frames_decoded = 100;
  e2e.frames_dropped = 2;
  e2e.frame_drop_delta = 1;
  BrowserAudioE2eMetrics audio;
  audio.valid = true;
  audio.e2e_ms = 185.0;
  audio.jitter_buffer_ms = 60.0;
  audio.decode_ms = 12.5;
  audio.playout_ms = 20.0;
  audio.fps = 49.5;
  audio.packets_received = 500;
  audio.packets_lost = 1;
  collector.set_browser_e2e(e2e, audio, 6'000'000'000LL);

  collector.set_quality(2, AdaptiveVideoParams{1024, 576, 15, 2'000'000});
  AudioMediaState state;
  state.enabled = true;
  state.available = true;
  state.ptt_active = true;
  collector.set_audio_media_state(state);
  AiBranchMetrics ai;
  ai.available = true;
  ai.frames = 7;
  collector.set_ai_branch_metrics(ai);

  const auto snapshot = collector.snapshot(6'500'000'000LL);
  EXPECT_TRUE(snapshot.browser_e2e.valid);
  EXPECT_EQ(snapshot.browser_e2e.session_id, "op-1");
  EXPECT_EQ(snapshot.browser_e2e.age_ms, 500);
  EXPECT_NEAR(snapshot.browser_e2e.packet_loss, 0.01, 1e-9);
  EXPECT_EQ(snapshot.browser_e2e.frame_drop_delta, 1u);
  EXPECT_TRUE(snapshot.audio_browser_e2e.valid);
  EXPECT_NEAR(snapshot.audio_browser_e2e.e2e_ms, 185.0, 1e-9);
  EXPECT_EQ(snapshot.audio_browser_e2e.packets_received, 500u);
  EXPECT_TRUE(snapshot.clock.valid);
  EXPECT_NEAR(snapshot.clock.offset_ms, 123.4, 1e-9);
  EXPECT_NEAR(snapshot.clock.uncertainty_ms, 0.8, 1e-9);
  EXPECT_EQ(snapshot.clock.samples, 10u);
  EXPECT_EQ(snapshot.clock.age_ms, 1'500);
  EXPECT_TRUE(snapshot.quality_valid);
  EXPECT_EQ(snapshot.quality_level, 2);
  EXPECT_EQ(snapshot.quality_params.width, 1024);
  EXPECT_TRUE(snapshot.audio_media.available);
  EXPECT_TRUE(snapshot.ai.available);
  EXPECT_EQ(snapshot.ai.frames, 7u);
}
}  // namespace
