#include "quality_ladder.hpp"

#include <algorithm>

namespace {
constexpr VideoParams kLadder[QualityLadder::kLevelCount] = {
    {1536, 864, 30, 4000000},  // L0 full baseline
    {1280, 720, 21, 2800000},  // L1
    {1024, 576, 15, 2000000},  // L2
    {896, 512, 11, 1400000},   // L3
    {768, 432, 10, 1000000},   // L4
};
}

VideoParams QualityLadder::level(int level) {
  return kLadder[clampLevel(level)];
}

int QualityLadder::clampLevel(int level) {
  return std::max(0, std::min(kLevelCount - 1, level));
}

AdaptiveQualityController::AdaptiveQualityController(AdaptiveConfig cfg,
                                                     VideoParams baseline,
                                                     ApplyFn on_apply)
    : cfg_(cfg), on_apply_(std::move(on_apply)), baseline_(baseline),
      last_applied_(baseline) {}

void AdaptiveQualityController::resetWindowLocked(int64_t now_ms) {
  window_start_ms_ = now_ms;
  window_samples_ = 0;
  window_high_ = 0;
}

bool AdaptiveQualityController::reportIsBadLocked(const E2eReport& r) const {
  if (r.loss_percent >= cfg_.bad_loss_percent) return true;
  if (r.rtt_ms >= cfg_.bad_rtt_ms) return true;
  if (r.jitter_buffer_ms >= cfg_.bad_jitter_ms) return true;
  if (r.video_buffer_ms >= cfg_.bad_total_playback_ms) return true;
  if (r.total_playback_ms >= cfg_.bad_total_playback_ms) return true;
  const int expected_fps = paramsForLevelLocked(level_).fps;
  if (r.fps > 0.0 && expected_fps > 0 &&
      r.fps * 100.0 <
          static_cast<double>(expected_fps) * cfg_.min_fps_ratio_percent)
    return true;
  if (r.frame_drop_delta >=
      static_cast<uint64_t>(cfg_.bad_frame_drop_delta))
    return true;
  return false;
}

VideoParams AdaptiveQualityController::paramsForLevelLocked(int level) const {
  if (level <= 0) return baseline_;
  return QualityLadder::level(level);
}

void AdaptiveQualityController::onReport(const E2eReport& report,
                                         int64_t now_ms) {
  std::lock_guard<std::mutex> lock(mu_);
  if (!cfg_.enabled) return;
  // Keep the latest snapshot; tick() decides which reports are new.
  latest_ = report;
  last_report_ms_ = now_ms;
  have_report_ = true;
}

void AdaptiveQualityController::tick(int64_t now_ms) {
  std::lock_guard<std::mutex> lock(mu_);
  if (!cfg_.enabled) return;
  if (window_start_ms_ < 0) resetWindowLocked(now_ms);

  // Startup / cooldown observation: do not sample or decide, and do not
  // advance report_count so the first report after cooldown counts.
  if (now_ms < suppress_until_ms_) return;

  const bool fresh_now = have_report_ &&
                         (now_ms - last_report_ms_) <= cfg_.feedback_timeout_ms;
  const bool current_bad = fresh_now && reportIsBadLocked(latest_);
  const bool has_new_report =
      have_report_ && latest_.report_count > last_seen_report_count_;
  if (has_new_report) {
    last_seen_report_count_ = latest_.report_count;
    ++window_samples_;
    if (current_bad) ++window_high_;
  }

  if (now_ms - window_start_ms_ < cfg_.decision_window_ms) return;

  const int samples = window_samples_;
  const int bad_percent = samples > 0 ? window_high_ * 100 / samples : 0;
  // Feedback timeout: bad until L2, never deeper; otherwise a bad window
  // (>=30% bad samples) downgrades one level.
  const bool bad =
      (!fresh_now && cfg_.no_feedback_as_bad &&
       level_ < cfg_.no_feedback_max_level) ||
      (samples > 0 && bad_percent >= cfg_.bad_window_percent);
  resetWindowLocked(now_ms);

  const int old_level = level_;
  if (bad) {
    good_windows_ = 0;
    if (level_ < QualityLadder::kLevelCount - 1) ++level_;
  } else if (!fresh_now && level_ > cfg_.no_feedback_max_level) {
    // Feedback gone but level was pushed too deep: climb back to L2.
    good_windows_ = 0;
    --level_;
  } else if (level_ > 0 && fresh_now && !current_bad) {
    // Recovery is slow: 3 consecutive good windows.
    if (++good_windows_ >= cfg_.good_samples_to_recover) {
      good_windows_ = 0;
      --level_;
    }
  } else {
    good_windows_ = 0;
  }

  if (level_ != old_level) {
    applyLevelLocked(old_level, level_, now_ms, bad ? "bad_window" : "level",
                     bad_percent, samples);
  }
}

void AdaptiveQualityController::onManualConfig(const VideoParams& baseline,
                                               int64_t now_ms) {
  std::lock_guard<std::mutex> lock(mu_);
  const int old_level = level_;
  baseline_ = baseline;
  level_ = 0;
  good_windows_ = 0;
  have_report_ = false;
  latest_ = E2eReport{};
  last_seen_report_count_ = 0;
  resetWindowLocked(now_ms);
  // Manual config resets to the full baseline and enters an observation
  // period during which reports are ignored for decisions.
  suppress_until_ms_ = now_ms + cfg_.cooldown_ms;
  applyLevelLocked(old_level, 0, now_ms, "manual", 0, 0);
}

void AdaptiveQualityController::applyLevelLocked(int from_level, int to_level,
                                                 int64_t now_ms,
                                                 const std::string& kind,
                                                 int bad_percent, int samples) {
  const VideoParams p = paramsForLevelLocked(to_level);
  last_applied_ = p;
  last_change_ms_ = now_ms;
  suppress_until_ms_ = now_ms + cfg_.cooldown_ms;
  resetWindowLocked(now_ms);
  good_windows_ = 0;
  if (on_apply_) on_apply_(to_level, p);
  events_.push_back(
      {now_ms, kind, from_level, to_level, bad_percent, samples, p});
}

int AdaptiveQualityController::currentLevel() const {
  std::lock_guard<std::mutex> lock(mu_);
  return level_;
}

VideoParams AdaptiveQualityController::currentParams() const {
  std::lock_guard<std::mutex> lock(mu_);
  return last_applied_;
}

VideoParams AdaptiveQualityController::paramsForLevel(int level) const {
  std::lock_guard<std::mutex> lock(mu_);
  return paramsForLevelLocked(level);
}

VideoParams AdaptiveQualityController::baseline() const {
  std::lock_guard<std::mutex> lock(mu_);
  return baseline_;
}

std::vector<AdaptiveQualityController::Event>
AdaptiveQualityController::events() const {
  std::lock_guard<std::mutex> lock(mu_);
  return events_;
}
