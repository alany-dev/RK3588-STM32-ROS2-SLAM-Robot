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
#include "robot_webrtc/av/webrtc/adaptive_quality.hpp"

#include <algorithm>

namespace robot_webrtc::av
{
namespace
{
constexpr AdaptiveVideoParams kLadder[QualityLadder::kLevelCount] = {
  {1536, 864, 30, 4'000'000},  // L0 full baseline
  {1280, 720, 21, 2'800'000},  // L1
  {1024, 576, 15, 2'000'000},  // L2
  {896, 512, 11, 1'400'000},   // L3
  {768, 432, 10, 1'000'000},   // L4
};
}  // namespace

AdaptiveVideoParams QualityLadder::level(int level)
{
  return kLadder[clamp_level(level)];
}

int QualityLadder::clamp_level(int level)
{
  return std::max(0, std::min(kLevelCount - 1, level));
}

AdaptiveQualityController::AdaptiveQualityController(
  AdaptiveQualityConfig config, AdaptiveVideoParams baseline,
  ApplyFn on_apply)
: config_(config),
  on_apply_(std::move(on_apply)),
  baseline_(baseline),
  last_applied_(baseline)
{
  config_.decision_window_ms = std::max(100, config_.decision_window_ms);
  config_.bad_window_percent = std::clamp(config_.bad_window_percent, 1, 100);
  config_.good_samples_to_recover =
    std::clamp(config_.good_samples_to_recover, 1, 20);
  config_.cooldown_ms = std::max(0, config_.cooldown_ms);
  config_.feedback_timeout_ms = std::max(1000, config_.feedback_timeout_ms);
  config_.no_feedback_max_level =
    std::clamp(config_.no_feedback_max_level, 0, QualityLadder::kLevelCount - 1);
  config_.bad_loss_percent = std::clamp(config_.bad_loss_percent, 1, 100);
  config_.bad_rtt_ms = std::max(1, config_.bad_rtt_ms);
  config_.bad_jitter_ms = std::max(1, config_.bad_jitter_ms);
  config_.bad_total_playback_ms = std::max(1, config_.bad_total_playback_ms);
  config_.min_fps_ratio_percent =
    std::clamp(config_.min_fps_ratio_percent, 10, 100);
  config_.bad_frame_drop_delta = std::max(0, config_.bad_frame_drop_delta);
}

void AdaptiveQualityController::reset_window_locked(int64_t now_ms)
{
  window_start_ms_ = now_ms;
  window_samples_ = 0;
  window_high_ = 0;
}

bool AdaptiveQualityController::report_is_bad_locked(
  const AdaptiveE2eReport & report) const
{
  if (report.loss_percent >= config_.bad_loss_percent) {
    return true;
  }
  if (report.rtt_ms >= config_.bad_rtt_ms) {
    return true;
  }
  if (report.jitter_buffer_ms >= config_.bad_jitter_ms) {
    return true;
  }
  if (report.video_buffer_ms >= config_.bad_total_playback_ms) {
    return true;
  }
  if (report.total_playback_ms >= config_.bad_total_playback_ms) {
    return true;
  }
  const int expected_fps = params_for_level_locked(level_).fps;
  if (report.fps > 0.0 && expected_fps > 0 &&
    report.fps * 100.0 <
    static_cast<double>(expected_fps) * config_.min_fps_ratio_percent)
  {
    return true;
  }
  if (report.frame_drop_delta >=
    static_cast<uint64_t>(config_.bad_frame_drop_delta))
  {
    return true;
  }
  return false;
}

AdaptiveVideoParams AdaptiveQualityController::params_for_level_locked(
  int level) const
{
  if (level <= 0) {
    return baseline_;
  }
  return QualityLadder::level(level);
}

void AdaptiveQualityController::on_report(
  const AdaptiveE2eReport & report, int64_t now_ms)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (!config_.enabled) {
    return;
  }
  latest_ = report;
  last_report_ms_ = now_ms;
  have_report_ = true;
}

void AdaptiveQualityController::tick(int64_t now_ms)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (!config_.enabled) {
    return;
  }
  if (window_start_ms_ < 0) {
    reset_window_locked(now_ms);
  }

  // Startup / cooldown observation: do not sample or decide, and do not
  // advance report_count so the first report after cooldown counts.
  if (now_ms < suppress_until_ms_) {
    return;
  }
  if (window_start_ms_ < suppress_until_ms_) {
    // The cooldown ended: start a fresh decision window at the first tick
    // after it instead of judging an already-expired window with one sample.
    reset_window_locked(now_ms);
  }

  const bool fresh_now = have_report_ &&
    (now_ms - last_report_ms_) <= config_.feedback_timeout_ms;
  const bool current_bad = fresh_now && report_is_bad_locked(latest_);
  const bool has_new_report =
    have_report_ && latest_.report_count > last_seen_report_count_;
  if (has_new_report) {
    last_seen_report_count_ = latest_.report_count;
    ++window_samples_;
    if (current_bad) {
      ++window_high_;
    }
  }

  if (now_ms - window_start_ms_ < config_.decision_window_ms) {
    return;
  }

  const int samples = window_samples_;
  const int bad_percent = samples > 0 ? window_high_ * 100 / samples : 0;
  // Feedback timeout: bad until L2, never deeper; otherwise a bad window
  // (>=30% bad samples) downgrades one level.
  const bool bad =
    (!fresh_now && config_.no_feedback_as_bad &&
    level_ < config_.no_feedback_max_level) ||
    (samples > 0 && bad_percent >= config_.bad_window_percent);
  reset_window_locked(now_ms);

  const int old_level = level_;
  if (bad) {
    good_windows_ = 0;
    if (level_ < QualityLadder::kLevelCount - 1) {
      ++level_;
    }
  } else if (!fresh_now && level_ > config_.no_feedback_max_level) {
    // Feedback gone but level was pushed too deep: climb back to L2.
    good_windows_ = 0;
    --level_;
  } else if (level_ > 0 && fresh_now && !current_bad) {
    // Recovery is slow: 3 consecutive good windows.
    if (++good_windows_ >= config_.good_samples_to_recover) {
      good_windows_ = 0;
      --level_;
    }
  } else {
    good_windows_ = 0;
  }

  if (level_ != old_level) {
    apply_level_locked(
      old_level, level_, now_ms, bad ? "bad_window" : "level",
      bad_percent, samples);
  }
}

void AdaptiveQualityController::on_manual_config(
  const AdaptiveVideoParams & baseline, int64_t now_ms)
{
  std::lock_guard<std::mutex> lock(mutex_);
  const int old_level = level_;
  baseline_ = baseline;
  level_ = 0;
  good_windows_ = 0;
  have_report_ = false;
  latest_ = AdaptiveE2eReport{};
  last_seen_report_count_ = 0;
  reset_window_locked(now_ms);
  // Manual config resets to the full baseline and enters an observation
  // period during which reports are ignored for decisions.
  suppress_until_ms_ = now_ms + config_.cooldown_ms;
  apply_level_locked(old_level, 0, now_ms, "manual", 0, 0);
}

void AdaptiveQualityController::reset_feedback(int64_t now_ms)
{
  std::lock_guard<std::mutex> lock(mutex_);
  have_report_ = false;
  latest_ = AdaptiveE2eReport{};
  last_seen_report_count_ = 0;
  last_report_ms_ = -1;
  good_windows_ = 0;
  reset_window_locked(now_ms);
}

void AdaptiveQualityController::apply_level_locked(
  int from_level, int to_level, int64_t now_ms, const std::string & kind,
  int bad_percent, int samples)
{
  const AdaptiveVideoParams params = params_for_level_locked(to_level);
  last_applied_ = params;
  last_change_ms_ = now_ms;
  suppress_until_ms_ = now_ms + config_.cooldown_ms;
  reset_window_locked(now_ms);
  good_windows_ = 0;
  if (on_apply_) {
    on_apply_(to_level, params);
  }
  events_.push_back(
    {now_ms, kind, from_level, to_level, bad_percent, samples, params});
}

int AdaptiveQualityController::current_level() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return level_;
}

AdaptiveVideoParams AdaptiveQualityController::current_params() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return last_applied_;
}

AdaptiveVideoParams AdaptiveQualityController::params_for_level(int level) const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return params_for_level_locked(level);
}

AdaptiveVideoParams AdaptiveQualityController::baseline() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return baseline_;
}

std::vector<AdaptiveQualityController::Event>
AdaptiveQualityController::events() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return events_;
}
}  // namespace robot_webrtc::av
