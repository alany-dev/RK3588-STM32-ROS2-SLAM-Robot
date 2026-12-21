// Weak-network five-level quality ladder and adaptive controller for the
// RK3588 robot WebRTC video link (ticket 04 benchmark; consumed by ticket 12).
//
// Pure logic: no libdatachannel, no MPP, no threads. The caller feeds e2e
// reports (from the primary operator viewer only) and calls tick() every
// ~200 ms; decisions happen at 2 s window boundaries. The algorithm follows
// 参考项目/webrtc/av_track/src/adaptive_quality_controller.cpp, with the fixed
// five-level ladder from the wayfinder ticket 08 table.
#pragma once

#include <cstdint>
#include <functional>
#include <mutex>
#include <string>
#include <vector>

struct VideoParams {
  int width = 1536;
  int height = 864;
  int fps = 30;
  int bitrate_bps = 4000000;

  bool operator==(const VideoParams& o) const {
    return width == o.width && height == o.height && fps == o.fps &&
           bitrate_bps == o.bitrate_bps;
  }
  bool operator!=(const VideoParams& o) const { return !(*this == o); }
};

// One browser e2e_report (av-control JSON). loss_percent is 0..100.
struct E2eReport {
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

struct AdaptiveConfig {
  bool enabled = true;
  int decision_window_ms = 2000;   // 2 s decision window
  int bad_window_percent = 30;     // >=30% bad samples -> bad window
  int good_samples_to_recover = 3; // 3 consecutive good windows -> up one level
  int cooldown_ms = 5000;          // observation/cooldown after each change
  int feedback_timeout_ms = 7000;  // no feedback > 7 s
  bool no_feedback_as_bad = true;
  int no_feedback_max_level = 2;   // no feedback converges to L2, never deeper
  int bad_loss_percent = 2;
  int bad_rtt_ms = 300;
  int bad_jitter_ms = 150;
  int bad_total_playback_ms = 200;
  int min_fps_ratio_percent = 70;
  int bad_frame_drop_delta = 2;
};

// Fixed five-level ladder (ticket 08 table). Level 0 is the full baseline.
class QualityLadder {
 public:
  static constexpr int kLevelCount = 5;
  static VideoParams level(int level);
  static int clampLevel(int level);
};

class AdaptiveQualityController {
 public:
  struct Event {
    int64_t ts_ms = 0;
    std::string kind;  // "level", "manual", "bad_window", "no_feedback"
    int from_level = 0;
    int to_level = 0;
    int bad_percent = 0;
    int window_samples = 0;
    VideoParams params;
  };
  using ApplyFn = std::function<void(int level, const VideoParams&)>;

  AdaptiveQualityController(AdaptiveConfig cfg, VideoParams baseline,
                            ApplyFn on_apply);

  // Feed one e2e report (must already be filtered to the primary viewer).
  // The latest report snapshot is kept; tick() counts each new report_count
  // once, so callers may push reports at any rate.
  void onReport(const E2eReport& report, int64_t now_ms);
  // Periodic decision tick (recommended every 200 ms).
  void tick(int64_t now_ms);
  // Manual media config: becomes the new L0 baseline, resets to level 0 and
  // enters a cooldown observation period.
  void onManualConfig(const VideoParams& baseline, int64_t now_ms);

  int currentLevel() const;
  VideoParams currentParams() const;
  VideoParams paramsForLevel(int level) const;
  VideoParams baseline() const;
  std::vector<Event> events() const;

 private:
  void resetWindowLocked(int64_t now_ms);
  bool reportIsBadLocked(const E2eReport& r) const;
  VideoParams paramsForLevelLocked(int level) const;
  void applyLevelLocked(int from_level, int to_level, int64_t now_ms,
                        const std::string& kind, int bad_percent, int samples);

  AdaptiveConfig cfg_;
  ApplyFn on_apply_;
  mutable std::mutex mu_;
  VideoParams baseline_;
  VideoParams last_applied_;
  E2eReport latest_;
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
