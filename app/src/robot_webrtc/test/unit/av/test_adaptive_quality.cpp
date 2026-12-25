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
#include <vector>

#include "robot_webrtc/av/webrtc/adaptive_quality.hpp"

namespace
{
using robot_webrtc::av::AdaptiveE2eReport;
using robot_webrtc::av::AdaptiveQualityConfig;
using robot_webrtc::av::AdaptiveQualityController;
using robot_webrtc::av::AdaptiveVideoParams;
using robot_webrtc::av::QualityLadder;

AdaptiveE2eReport goodReport(uint64_t count)
{
  AdaptiveE2eReport report;
  report.loss_percent = 0.0;
  report.rtt_ms = 30;
  report.jitter_buffer_ms = 10;
  report.video_buffer_ms = 20;
  report.total_playback_ms = 20;
  report.fps = 30;
  report.frame_drop_delta = 0;
  report.report_count = count;
  return report;
}

AdaptiveE2eReport badReport(uint64_t count)
{
  AdaptiveE2eReport report = goodReport(count);
  report.loss_percent = 8.0;
  report.rtt_ms = 600;
  report.fps = 8;
  report.frame_drop_delta = 5;
  return report;
}

// Advance the clock by ms, ticking every 200 ms like the bridge poll loop.
void advance(AdaptiveQualityController & controller, int64_t & time_ms, int64_t ms)
{
  const int64_t end = time_ms + ms;
  while (time_ms + 200 <= end) {
    time_ms += 200;
    controller.tick(time_ms);
  }
}

// One decision window: push a report (new count), then tick 2 s.
void window(
  AdaptiveQualityController & controller, const AdaptiveE2eReport & report,
  int64_t & time_ms)
{
  controller.on_report(report, time_ms);
  advance(controller, time_ms, 2000);
}

TEST(AdaptiveQualityTest, LadderTableMatchesTicket04)
{
  const int widths[] = {1536, 1280, 1024, 896, 768};
  const int heights[] = {864, 720, 576, 512, 432};
  const int fps[] = {30, 21, 15, 11, 10};
  const int bitrates[] = {4'000'000, 2'800'000, 2'000'000, 1'400'000, 1'000'000};
  for (int i = 0; i < 5; ++i) {
    const AdaptiveVideoParams params = QualityLadder::level(i);
    EXPECT_EQ(params.width, widths[i]);
    EXPECT_EQ(params.height, heights[i]);
    EXPECT_EQ(params.fps, fps[i]);
    EXPECT_EQ(params.bitrate_bps, bitrates[i]);
    EXPECT_EQ(params.width % 16, 0);
    EXPECT_EQ(params.height % 16, 0);
  }
  EXPECT_EQ(QualityLadder::clamp_level(-3), 0);
  EXPECT_EQ(QualityLadder::clamp_level(99), 4);
}

TEST(AdaptiveQualityTest, DowngradesOneLevelPerBadWindowToL4)
{
  std::vector<int> applied;
  AdaptiveQualityController controller(
    AdaptiveQualityConfig{}, AdaptiveVideoParams{},
    [&applied](int level, const AdaptiveVideoParams &) {
      applied.push_back(level);
    });
  int64_t time_ms = 0;
  controller.tick(time_ms);
  window(controller, badReport(1), time_ms);
  EXPECT_EQ(controller.current_level(), 1);
  advance(controller, time_ms, 5200);
  window(controller, badReport(2), time_ms);
  EXPECT_EQ(controller.current_level(), 2);
  advance(controller, time_ms, 5200);
  window(controller, badReport(3), time_ms);
  EXPECT_EQ(controller.current_level(), 3);
  advance(controller, time_ms, 5200);
  window(controller, badReport(4), time_ms);
  EXPECT_EQ(controller.current_level(), 4);
  advance(controller, time_ms, 5200);
  window(controller, badReport(5), time_ms);
  EXPECT_EQ(controller.current_level(), 4);
  ASSERT_EQ(applied.size(), 4u);
  EXPECT_EQ(applied[0], 1);
  EXPECT_EQ(applied[3], 4);
}

TEST(AdaptiveQualityTest, RecoversAfterThreeGoodWindowsAndCooldown)
{
  AdaptiveQualityController controller(
    AdaptiveQualityConfig{}, AdaptiveVideoParams{},
    [](int, const AdaptiveVideoParams &) {});
  int64_t time_ms = 0;
  controller.tick(time_ms);
  window(controller, badReport(1), time_ms);
  advance(controller, time_ms, 5200);
  window(controller, badReport(2), time_ms);
  EXPECT_EQ(controller.current_level(), 2);
  advance(controller, time_ms, 5200);
  window(controller, goodReport(3), time_ms);
  EXPECT_EQ(controller.current_level(), 2);
  window(controller, goodReport(4), time_ms);
  EXPECT_EQ(controller.current_level(), 2);
  window(controller, goodReport(5), time_ms);
  EXPECT_EQ(controller.current_level(), 1);
  advance(controller, time_ms, 5200);
  window(controller, goodReport(6), time_ms);
  window(controller, goodReport(7), time_ms);
  window(controller, goodReport(8), time_ms);
  EXPECT_EQ(controller.current_level(), 0);
}

TEST(AdaptiveQualityTest, NoFeedbackCapsAtL2)
{
  AdaptiveQualityController controller(
    AdaptiveQualityConfig{}, AdaptiveVideoParams{},
    [](int, const AdaptiveVideoParams &) {});
  int64_t time_ms = 0;
  controller.tick(time_ms);
  advance(controller, time_ms, 30000);
  EXPECT_EQ(controller.current_level(), 2);
  window(controller, goodReport(1), time_ms);
  advance(controller, time_ms, 30000);
  EXPECT_EQ(controller.current_level(), 2);
}

TEST(AdaptiveQualityTest, NoFeedbackReturnsToL2FromDeeperLevel)
{
  AdaptiveQualityController controller(
    AdaptiveQualityConfig{}, AdaptiveVideoParams{},
    [](int, const AdaptiveVideoParams &) {});
  int64_t time_ms = 0;
  controller.tick(time_ms);
  for (uint64_t i = 1; i <= 4; ++i) {
    window(controller, badReport(i), time_ms);
    advance(controller, time_ms, 5200);
  }
  EXPECT_EQ(controller.current_level(), 4);
  advance(controller, time_ms, 30000);
  EXPECT_EQ(controller.current_level(), 2);
}

TEST(AdaptiveQualityTest, ManualConfigResetsToFullBaseline)
{
  std::vector<AdaptiveVideoParams> applied;
  AdaptiveQualityController controller(
    AdaptiveQualityConfig{}, AdaptiveVideoParams{},
    [&applied](int, const AdaptiveVideoParams & params) {
      applied.push_back(params);
    });
  int64_t time_ms = 0;
  controller.tick(time_ms);
  window(controller, badReport(1), time_ms);
  advance(controller, time_ms, 5200);
  window(controller, badReport(2), time_ms);
  EXPECT_EQ(controller.current_level(), 2);

  AdaptiveVideoParams manual;
  manual.width = 1280;
  manual.height = 720;
  manual.fps = 24;
  manual.bitrate_bps = 2'500'000;
  controller.on_manual_config(manual, time_ms);
  EXPECT_EQ(controller.current_level(), 0);
  EXPECT_EQ(controller.current_params(), manual);
  ASSERT_FALSE(applied.empty());
  EXPECT_EQ(applied.back(), manual);
  // Observation period: a bad report right after the reset does not
  // downgrade until the cooldown has passed.
  window(controller, badReport(10), time_ms);
  EXPECT_EQ(controller.current_level(), 0);
}

TEST(AdaptiveQualityTest, CooldownRestartsTheDecisionWindowBeforeJudging)
{
  AdaptiveQualityController controller(
    AdaptiveQualityConfig{}, AdaptiveVideoParams{},
    [](int, const AdaptiveVideoParams &) {});
  int64_t time_ms = 0;
  controller.tick(time_ms);
  controller.on_report(badReport(1), time_ms);
  for (time_ms = 200; time_ms <= 2000; time_ms += 200) {
    controller.tick(time_ms);
  }
  ASSERT_EQ(controller.current_level(), 1);
  // Cooldown runs until 7000 ms. A new bad report arrives just before it
  // ends; the first tick after cooldown must open a fresh 2 s window rather
  // than immediately judge an expired window with that single sample.
  controller.on_report(badReport(2), 6990);
  controller.tick(7000);
  EXPECT_EQ(controller.current_level(), 1);
  for (time_ms = 7200; time_ms <= 9000; time_ms += 200) {
    controller.tick(time_ms);
  }
  EXPECT_EQ(controller.current_level(), 2);
}

TEST(AdaptiveQualityTest, DuplicateReportsAreCountedOnce)
{
  AdaptiveQualityController controller(
    AdaptiveQualityConfig{}, AdaptiveVideoParams{},
    [](int, const AdaptiveVideoParams &) {});
  int64_t time_ms = 0;
  controller.tick(time_ms);
  for (int i = 0; i < 10; ++i) {
    controller.on_report(badReport(1), time_ms + i * 200);
    controller.tick(time_ms + i * 200);
  }
  time_ms = 2000;
  controller.tick(time_ms);
  EXPECT_EQ(controller.current_level(), 1);
}

TEST(AdaptiveQualityTest, FpsRatioIsMeasuredAgainstCurrentLevel)
{
  AdaptiveQualityController controller(
    AdaptiveQualityConfig{}, AdaptiveVideoParams{},
    [](int, const AdaptiveVideoParams &) {});
  int64_t time_ms = 0;
  controller.tick(time_ms);
  AdaptiveE2eReport report = goodReport(1);
  report.fps = 20;  // < 30 * 0.7
  window(controller, report, time_ms);
  EXPECT_EQ(controller.current_level(), 1);
}

TEST(AdaptiveQualityTest, OneBadReportInFourIsNotABadWindow)
{
  AdaptiveQualityController controller(
    AdaptiveQualityConfig{}, AdaptiveVideoParams{},
    [](int, const AdaptiveVideoParams &) {});
  int64_t time_ms = 0;
  controller.tick(time_ms);
  controller.on_report(badReport(1), time_ms);
  advance(controller, time_ms, 500);
  controller.on_report(goodReport(2), time_ms);
  advance(controller, time_ms, 500);
  controller.on_report(goodReport(3), time_ms);
  advance(controller, time_ms, 500);
  controller.on_report(goodReport(4), time_ms);
  advance(controller, time_ms, 500);
  EXPECT_EQ(controller.current_level(), 0);
}

TEST(AdaptiveQualityTest, ResetFeedbackLetsANewPrimaryReportCount)
{
  AdaptiveQualityController controller(
    AdaptiveQualityConfig{}, AdaptiveVideoParams{},
    [](int, const AdaptiveVideoParams &) {});
  int64_t time_ms = 0;
  controller.tick(time_ms);
  // The old primary already reported count 5; after switching viewers the
  // new one starts at count 1 and must still be accepted.
  controller.on_report(goodReport(5), time_ms);
  advance(controller, time_ms, 1000);
  controller.reset_feedback(time_ms);
  controller.on_report(badReport(1), time_ms);
  advance(controller, time_ms, 2000);
  EXPECT_EQ(controller.current_level(), 1);
}

TEST(AdaptiveQualityTest, DisabledControllerNeverChangesLevel)
{
  AdaptiveQualityConfig config;
  config.enabled = false;
  AdaptiveQualityController controller(
    config, AdaptiveVideoParams{}, [](int, const AdaptiveVideoParams &) {});
  int64_t time_ms = 0;
  controller.tick(time_ms);
  window(controller, badReport(1), time_ms);
  advance(controller, time_ms, 30000);
  EXPECT_EQ(controller.current_level(), 0);
}
}  // namespace
