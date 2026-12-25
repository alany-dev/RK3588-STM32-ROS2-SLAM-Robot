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
#include <functional>
#include <mutex>
#include <string>
#include <vector>

namespace robot_webrtc::av
{
// Five-level weak-network quality ladder and adaptive controller for the AV
// WebRTC video link (ticket 04 benchmark parameters, consumed by ticket 12).
//
// Pure logic: no libdatachannel, no MPP, no threads. The caller feeds e2e
// reports from the primary operator viewer and calls tick() every poll; the
// controller decides at 2 s window boundaries. The algorithm follows
// 参考项目/webrtc/av_track/src/adaptive_quality_controller.cpp with the fixed
// five-level ladder from the ticket 04 table.
struct AdaptiveVideoParams
{
  int width = 1536;
  int height = 864;
  int fps = 30;
  int bitrate_bps = 4'000'000;

  bool operator==(const AdaptiveVideoParams & other) const
  {
    return width == other.width && height == other.height &&
           fps == other.fps && bitrate_bps == other.bitrate_bps;
  }
  bool operator!=(const AdaptiveVideoParams & other) const
  {
    return !(*this == other);
  }
};

// One browser e2e_report (av-control JSON). loss_percent is 0..100.
struct AdaptiveE2eReport
{
  double loss_percent = 0.0;
  double rtt_ms = 0.0;
  double jitter_buffer_ms = 0.0;
  double video_buffer_ms = 0.0;
  double total_playback_ms = 0.0;
  double decode_ms = 0.0;
  double fps = 0.0;
  uint64_t frames_decoded = 0;
  uint64_t frames_dropped = 0;
  uint64_t frame_drop_delta = 0;
  uint64_t report_count = 0;
};

struct AdaptiveQualityConfig
{
  bool enabled = true;
  int decision_window_ms = 2000;
  // >= 30% bad samples in a window => bad window.
  int bad_window_percent = 30;
  // 3 consecutive good windows => climb one level.
  int good_samples_to_recover = 3;
  // Observation/cooldown after each change.
  int cooldown_ms = 5000;
  // No feedback for > 7 s converges to L2 and never deeper.
  int feedback_timeout_ms = 7000;
  bool no_feedback_as_bad = true;
  int no_feedback_max_level = 2;
  int bad_loss_percent = 2;
  int bad_rtt_ms = 300;
  int bad_jitter_ms = 150;
  int bad_total_playback_ms = 200;
  int min_fps_ratio_percent = 70;
  int bad_frame_drop_delta = 2;
};

// Fixed five-level ladder (ticket 04 table). Level 0 is the full baseline.
class QualityLadder
{
public:
  static constexpr int kLevelCount = 5;
  static AdaptiveVideoParams level(int level);
  static int clamp_level(int level);
};

class AdaptiveQualityController
{
public:
  struct Event
  {
    int64_t ts_ms = 0;
    // "level", "manual", "bad_window", "no_feedback"
    std::string kind;
    int from_level = 0;
    int to_level = 0;
    int bad_percent = 0;
    int window_samples = 0;
    AdaptiveVideoParams params;
  };
  using ApplyFn = std::function<void (int level, const AdaptiveVideoParams &)>;

  AdaptiveQualityController(
    AdaptiveQualityConfig config, AdaptiveVideoParams baseline,
    ApplyFn on_apply);

  // Feeds one e2e report (already filtered to the primary operator viewer).
  // The latest snapshot is kept; tick() counts each new report_count once so
  // callers may push reports at any rate.
  void on_report(const AdaptiveE2eReport & report, int64_t now_ms);
  // Periodic decision tick (the bridge calls it from its poll loop).
  void tick(int64_t now_ms);
  // Manual media config: becomes the new L0 baseline, resets to level 0 and
  // enters a cooldown observation period.
  void on_manual_config(const AdaptiveVideoParams & baseline, int64_t now_ms);
  // The primary operator viewer changed or disconnected: forget the last
  // report so a new viewer's report_count can never be mistaken for stale
  // feedback. The current level is kept; feedback timeout reapplies.
  void reset_feedback(int64_t now_ms);

  int current_level() const;
  AdaptiveVideoParams current_params() const;
  AdaptiveVideoParams params_for_level(int level) const;
  AdaptiveVideoParams baseline() const;
  std::vector<Event> events() const;

private:
  void reset_window_locked(int64_t now_ms);
  bool report_is_bad_locked(const AdaptiveE2eReport & report) const;
  AdaptiveVideoParams params_for_level_locked(int level) const;
  void apply_level_locked(
    int from_level, int to_level, int64_t now_ms, const std::string & kind,
    int bad_percent, int samples);

  AdaptiveQualityConfig config_;
  ApplyFn on_apply_;
  mutable std::mutex mutex_;
  AdaptiveVideoParams baseline_;
  AdaptiveVideoParams last_applied_;
  AdaptiveE2eReport latest_;
  int level_ = 0;
  int window_samples_ = 0;
  int window_high_ = 0;
  int good_windows_ = 0;
  int64_t window_start_ms_ = -1;
  int64_t suppress_until_ms_ = -1;
  int64_t last_change_ms_ = 0;
  int64_t last_report_ms_ = -1;
  uint64_t last_seen_report_count_ = 0;
  bool have_report_ = false;
  std::vector<Event> events_;
};
}  // namespace robot_webrtc::av
