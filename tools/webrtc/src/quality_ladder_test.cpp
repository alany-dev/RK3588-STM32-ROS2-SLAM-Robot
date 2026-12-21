// Deterministic tests for the weak-network quality ladder and controller.
// No board, no libdatachannel: the same controller is compiled into the
// publisher and driven by browser e2e reports on the board.
//
// The controller samples on tick() (200 ms in production) and counts each
// new report_count once per 2 s window; these tests mirror that cadence.
#include "quality_ladder.hpp"

#include <cstdio>
#include <vector>

static int failures = 0;
#define CHECK(cond)                                                        \
  do {                                                                     \
    if (!(cond)) {                                                         \
      std::fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
      ++failures;                                                          \
    }                                                                      \
  } while (0)

static E2eReport goodReport(uint64_t count) {
  E2eReport r;
  r.loss_percent = 0.0;
  r.rtt_ms = 30;
  r.jitter_buffer_ms = 10;
  r.video_buffer_ms = 20;
  r.total_playback_ms = 20;
  r.fps = 30;
  r.frame_drop_delta = 0;
  r.report_count = count;
  return r;
}

static E2eReport badReport(uint64_t count) {
  E2eReport r = goodReport(count);
  r.loss_percent = 8.0;
  r.rtt_ms = 600;
  r.fps = 8;
  r.frame_drop_delta = 5;
  return r;
}

// Advance the clock by ms, ticking every 200 ms like the publisher thread.
static void advance(AdaptiveQualityController& c, int64_t& t, int64_t ms) {
  const int64_t end = t + ms;
  while (t + 200 <= end) {
    t += 200;
    c.tick(t);
  }
}

// One decision window: push a report (new count), then tick 2 s.
static void window(AdaptiveQualityController& c, const E2eReport& r,
                   int64_t& t) {
  c.onReport(r, t);
  advance(c, t, 2000);
}

static void testLadderTable() {
  const int w[] = {1536, 1280, 1024, 896, 768};
  const int h[] = {864, 720, 576, 512, 432};
  const int f[] = {30, 21, 15, 11, 10};
  const int b[] = {4000000, 2800000, 2000000, 1400000, 1000000};
  for (int i = 0; i < 5; ++i) {
    auto p = QualityLadder::level(i);
    CHECK(p.width == w[i]);
    CHECK(p.height == h[i]);
    CHECK(p.fps == f[i]);
    CHECK(p.bitrate_bps == b[i]);
    CHECK(p.width % 16 == 0);
    CHECK(p.height % 16 == 0);
  }
  CHECK(QualityLadder::clampLevel(-3) == 0);
  CHECK(QualityLadder::clampLevel(99) == 4);
}

static void testDowngradeOnePerBadWindow() {
  std::vector<int> applied;
  AdaptiveQualityController c(
      AdaptiveConfig{}, VideoParams{}, [&](int level, const VideoParams&) {
        applied.push_back(level);
      });
  int64_t t = 0;
  c.tick(t);  // start the first decision window at t=0
  // First window starts at 0; a bad report and 2 s of ticks -> L1.
  window(c, badReport(1), t);
  CHECK(c.currentLevel() == 1);
  // Cooldown (5 s) suppresses decisions; then each bad window drops one.
  advance(c, t, 5200);
  window(c, badReport(2), t);
  CHECK(c.currentLevel() == 2);
  advance(c, t, 5200);
  window(c, badReport(3), t);
  CHECK(c.currentLevel() == 3);
  advance(c, t, 5200);
  window(c, badReport(4), t);
  CHECK(c.currentLevel() == 4);
  // Bottom clamp.
  advance(c, t, 5200);
  window(c, badReport(5), t);
  CHECK(c.currentLevel() == 4);
  CHECK(applied.size() == 4);
  CHECK(applied[0] == 1 && applied[3] == 4);
}

static void testRecoverAfterThreeGoodWindowsAndCooldown() {
  AdaptiveQualityController c(AdaptiveConfig{}, VideoParams{},
                              [](int, const VideoParams&) {});
  int64_t t = 0;
  c.tick(t);  // start the first decision window at t=0
  window(c, badReport(1), t);  // L1 at t=2000, cooldown until 7000
  advance(c, t, 5200);
  window(c, badReport(2), t);  // L2, cooldown until ~12200
  CHECK(c.currentLevel() == 2);
  // Three good windows: 2 s each, plus the cooldown already elapsed.
  advance(c, t, 5200);
  window(c, goodReport(3), t);  // good_windows=1
  CHECK(c.currentLevel() == 2);
  window(c, goodReport(4), t);  // good_windows=2
  CHECK(c.currentLevel() == 2);
  window(c, goodReport(5), t);  // good_windows=3 -> L1
  CHECK(c.currentLevel() == 1);
  // Next upgrade needs another 3 good windows and the 5 s cooldown.
  advance(c, t, 5200);
  window(c, goodReport(6), t);
  window(c, goodReport(7), t);
  window(c, goodReport(8), t);
  CHECK(c.currentLevel() == 0);
}

static void testNoFeedbackCapsAtL2() {
  AdaptiveQualityController c(AdaptiveConfig{}, VideoParams{},
                              [](int, const VideoParams&) {});
  int64_t t = 0;
  c.tick(t);  // start the first decision window at t=0
  // No report ever: every window bad until L2, then stop.
  advance(c, t, 30000);
  CHECK(c.currentLevel() == 2);
  // Feedback resumes and then goes stale again: still capped at L2.
  window(c, goodReport(1), t);
  advance(c, t, 30000);
  CHECK(c.currentLevel() == 2);
}

static void testNoFeedbackReturnsToL2FromDeeper() {
  AdaptiveQualityController c(AdaptiveConfig{}, VideoParams{},
                              [](int, const VideoParams&) {});
  int64_t t = 0;
  c.tick(t);  // start the first decision window at t=0
  for (uint64_t i = 1; i <= 4; ++i) {
    window(c, badReport(i), t);
    advance(c, t, 5200);
  }
  CHECK(c.currentLevel() == 4);
  // No feedback: climbs back one level per window until L2.
  advance(c, t, 30000);
  CHECK(c.currentLevel() == 2);
}

static void testManualConfigResetsToL0() {
  std::vector<VideoParams> applied;
  AdaptiveQualityController c(
      AdaptiveConfig{}, VideoParams{}, [&](int, const VideoParams& p) {
        applied.push_back(p);
      });
  int64_t t = 0;
  c.tick(t);  // start the first decision window at t=0
  window(c, badReport(1), t);
  advance(c, t, 5200);
  window(c, badReport(2), t);
  CHECK(c.currentLevel() == 2);
  VideoParams manual;
  manual.width = 1280;
  manual.height = 720;
  manual.fps = 24;
  manual.bitrate_bps = 2500000;
  c.onManualConfig(manual, t);
  CHECK(c.currentLevel() == 0);
  CHECK(c.currentParams() == manual);
  CHECK(applied.back() == manual);
  // Observation period: a bad report right after manual reset does not
  // downgrade until the cooldown has passed.
  window(c, badReport(10), t);
  CHECK(c.currentLevel() == 0);
}

static void testDuplicateReportsIgnored() {
  AdaptiveQualityController c(AdaptiveConfig{}, VideoParams{},
                              [](int, const VideoParams&) {});
  int64_t t = 0;
  c.tick(t);  // start the first decision window at t=0
  // The same report_count repeated every 200 ms for 2 s counts once.
  for (int i = 0; i < 10; ++i) {
    c.onReport(badReport(1), t + i * 200);
    c.tick(t + i * 200);
  }
  t = 2000;
  c.tick(t);
  CHECK(c.currentLevel() == 1);
}

static void testFpsRatioThreshold() {
  AdaptiveQualityController c(AdaptiveConfig{}, VideoParams{},
                              [](int, const VideoParams&) {});
  int64_t t = 0;
  c.tick(t);  // start the first decision window at t=0
  E2eReport r = goodReport(1);
  r.fps = 20;  // < 30*0.7 = 21
  window(c, r, t);
  CHECK(c.currentLevel() == 1);
}

static void testBadWindowRatioThreshold() {
  AdaptiveQualityController c(AdaptiveConfig{}, VideoParams{},
                              [](int, const VideoParams&) {});
  int64_t t = 0;
  c.tick(t);  // start the first decision window at t=0
  // 1 bad + 3 good reports = 25% < 30%: not a bad window.
  c.onReport(badReport(1), t);
  advance(c, t, 500);
  c.onReport(goodReport(2), t);
  advance(c, t, 500);
  c.onReport(goodReport(3), t);
  advance(c, t, 500);
  c.onReport(goodReport(4), t);
  advance(c, t, 500);
  CHECK(c.currentLevel() == 0);
}

int main() {
  testLadderTable();
  testDowngradeOnePerBadWindow();
  testRecoverAfterThreeGoodWindowsAndCooldown();
  testNoFeedbackCapsAtL2();
  testNoFeedbackReturnsToL2FromDeeper();
  testManualConfigResetsToL0();
  testDuplicateReportsIgnored();
  testFpsRatioThreshold();
  testBadWindowRatioThreshold();
  if (failures) {
    std::fprintf(stderr, "%d test(s) failed\n", failures);
    return 1;
  }
  std::printf("quality_ladder tests: all passed\n");
  return 0;
}
