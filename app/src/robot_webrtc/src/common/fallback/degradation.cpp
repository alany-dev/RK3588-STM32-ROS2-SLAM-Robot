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
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
// AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
// THE SOFTWARE.
#include "robot_webrtc/common/fallback/degradation.hpp"

#include <algorithm>
#include <cmath>
#include <string>
#include <utility>

#include "robot_webrtc/common/json/json_object.hpp"

namespace robot_webrtc::common
{
namespace
{
const char * const kServiceNames[] = {
  "capture", "isp", "rga", "eis", "mpp", "rknn", "audio", "webrtc"};

int64_t clamp_nonnegative(int64_t value)
{
  return value < 0 ? 0 : value;
}
}  // namespace

const char * service_id_name(ServiceId id)
{
  const size_t index = static_cast<size_t>(id);
  if (index >= static_cast<size_t>(ServiceId::kCount)) {
    return "unknown";
  }
  return kServiceNames[index];
}

bool parse_service_id(const std::string & text, ServiceId & out)
{
  for (size_t i = 0; i < static_cast<size_t>(ServiceId::kCount); ++i) {
    if (text == kServiceNames[i]) {
      out = static_cast<ServiceId>(i);
      return true;
    }
  }
  return false;
}

const char * service_status_name(ServiceStatus status)
{
  switch (status) {
    case ServiceStatus::kOk: return "ok";
    case ServiceStatus::kDegraded: return "degraded";
    case ServiceStatus::kDisabled: return "disabled";
  }
  return "disabled";
}

bool valid_fallback_config(const FallbackConfig & config, std::string & error)
{
  if (config.probe_interval_ns <= 0 ||
    config.probe_max_backoff_ns < config.probe_interval_ns)
  {
    error = "fallback probe interval/backoff must be positive and ordered";
    return false;
  }
  if (config.healthy_windows < 1 || config.healthy_windows > 10) {
    error = "fallback healthy_windows must be in 1..10";
    return false;
  }
  if (config.healthy_window_spacing_ns < 0) {
    error = "fallback healthy window spacing must be non-negative";
    return false;
  }
  return true;
}

bool parse_degradation_command(
  const std::string & payload, DegradationActionCommand & out)
{
  out = DegradationActionCommand{};
  JsonObject object;
  std::string parse_error;
  if (!object.parse(payload.data(), payload.size(), parse_error)) {
    return false;
  }
  JsonValue value;
  if (!object.get("action", value) || !value.is_string()) {
    return false;
  }
  const std::string action = value.text;
  if (action != "hold" && action != "retry" && action != "auto") {
    return false;
  }
  std::string target = "all";
  if (object.get("service", value) && value.is_string()) {
    target = value.text;
  } else if (object.get("target", value) && value.is_string()) {
    target = value.text;
  }
  if (target != "all") {
    ServiceId parsed = ServiceId::kCapture;
    if (!parse_service_id(target, parsed)) {
      return false;
    }
  }
  out.action = action;
  out.target = target;
  return true;
}

ServiceSupervisor::ServiceSupervisor(ServiceId id, FallbackConfig config)
: id_(id),
  config_(config)
{
  std::string error;
  if (!valid_fallback_config(config_, error)) {
    config_ = FallbackConfig();
  }
  probe_backoff_ns_ = config_.probe_interval_ns;
}

void ServiceSupervisor::mark_ok(int64_t)
{
  status_ = ServiceStatus::kOk;
  have_reason_ = false;
  reason_ = DegradedReason{};
  manual_hold_ = false;
  manual_retry_ = false;
  probe_scheduled_ = false;
  next_probe_ns_ = 0;
  probe_backoff_ns_ = config_.probe_interval_ns;
  healthy_count_ = 0;
  last_healthy_ns_ = 0;
}

void ServiceSupervisor::mark_disabled_clean()
{
  status_ = ServiceStatus::kDisabled;
  have_reason_ = false;
  reason_ = DegradedReason{};
  probe_scheduled_ = false;
  healthy_count_ = 0;
  last_healthy_ns_ = 0;
}

void ServiceSupervisor::mark_degraded(
  const std::string & reason, const std::string & error,
  const std::string & recovery_action, int64_t now_ns, int64_t epoch_ms)
{
  mark_degraded(
    reason, error, recovery_action, ServiceStatus::kDegraded, now_ns, epoch_ms);
}

void ServiceSupervisor::mark_degraded(
  const std::string & reason, const std::string & error,
  const std::string & recovery_action, ServiceStatus status,
  int64_t now_ns, int64_t epoch_ms)
{
  if (status == ServiceStatus::kOk) {
    status = ServiceStatus::kDegraded;
  }
  const bool same_reason = have_reason_ && reason_.reason == reason &&
    reason_.service == service_id_name(id_);
  status_ = status;
  if (!same_reason) {
    reason_.reason = reason;
    reason_.service = service_id_name(id_);
    reason_.since_ts = clamp_nonnegative(epoch_ms);
    healthy_count_ = 0;
    last_healthy_ns_ = 0;
    probe_backoff_ns_ = config_.probe_interval_ns;
    if (!manual_hold_) {
      manual_retry_ = false;
    }
  }
  reason_.last_error = error;
  reason_.recovery_action = recovery_action;
  have_reason_ = true;
  probe_scheduled_ = true;
  if (!manual_hold_ || manual_retry_) {
    // First probe after one probe interval from entering degradation.  If the
    // caller refreshed a still-degraded status, keep the existing schedule.
    if (same_reason && next_probe_ns_ > 0) {
      next_probe_ns_ = std::max(next_probe_ns_, now_ns);
    } else {
      next_probe_ns_ = now_ns + probe_backoff_ns_;
    }
  }
  reason_.manual_hold = manual_hold_;
}

bool ServiceSupervisor::probe_due(int64_t now_ns) const
{
  if (!have_reason_ || status_ == ServiceStatus::kOk) {
    return false;
  }
  if (manual_retry_ && manual_hold_) {
    return true;
  }
  if (manual_hold_) {
    return false;
  }
  if (healthy_count_ > 0) {
    return now_ns >= next_probe_ns_;
  }
  return probe_scheduled_ && now_ns >= next_probe_ns_;
}

void ServiceSupervisor::record_probe_failed(int64_t now_ns, const std::string & error)
{
  if (!have_reason_) {
    return;
  }
  if (!error.empty()) {
    reason_.last_error = error;
  }
  manual_retry_ = false;
  healthy_count_ = 0;
  last_healthy_ns_ = 0;
  probe_backoff_ns_ = std::min(
    config_.probe_max_backoff_ns,
    probe_backoff_ns_ > config_.probe_max_backoff_ns / 2 ?
    config_.probe_max_backoff_ns : probe_backoff_ns_ * 2);
  next_probe_ns_ = now_ns + probe_backoff_ns_;
  probe_scheduled_ = true;
}

bool ServiceSupervisor::record_primary_healthy(int64_t now_ns)
{
  if (!have_reason_ || status_ == ServiceStatus::kOk) {
    return false;
  }
  if (!should_count_healthy(now_ns)) {
    return false;
  }
  healthy_count_++;
  last_healthy_ns_ = now_ns;
  reason_.manual_hold = manual_hold_;
  if (healthy_count_ >= config_.healthy_windows) {
    mark_ok(now_ns);
    return true;
  }
  next_probe_ns_ = now_ns + std::max<int64_t>(
    1, config_.healthy_window_spacing_ns);
  probe_scheduled_ = true;
  return false;
}

bool ServiceSupervisor::should_count_healthy(int64_t now_ns) const
{
  if (manual_hold_ && !manual_retry_ && healthy_count_ == 0) {
    return false;
  }
  if (healthy_count_ > 0 && config_.healthy_window_spacing_ns > 0 &&
    now_ns - last_healthy_ns_ < config_.healthy_window_spacing_ns)
  {
    return false;
  }
  return true;
}

void ServiceSupervisor::hold()
{
  if (have_reason_) {
    manual_hold_ = true;
    manual_retry_ = false;
    reason_.manual_hold = true;
  }
}

void ServiceSupervisor::request_retry(int64_t now_ns)
{
  if (!have_reason_) {
    return;
  }
  manual_hold_ = true;
  manual_retry_ = true;
  reason_.manual_hold = true;
  healthy_count_ = 0;
  last_healthy_ns_ = 0;
  next_probe_ns_ = now_ns;
  probe_scheduled_ = true;
}

void ServiceSupervisor::auto_recover(int64_t now_ns)
{
  manual_hold_ = false;
  manual_retry_ = false;
  reason_.manual_hold = false;
  if (have_reason_) {
    probe_backoff_ns_ = config_.probe_interval_ns;
    healthy_count_ = 0;
    last_healthy_ns_ = 0;
    next_probe_ns_ = now_ns + probe_backoff_ns_;
    probe_scheduled_ = true;
  }
}

DegradationSupervisor::DegradationSupervisor(FallbackConfig config)
: config_(config)
{
  std::string error;
  if (!valid_fallback_config(config_, error)) {
    config_ = FallbackConfig();
  }
  services_.reserve(static_cast<size_t>(ServiceId::kCount));
  for (size_t i = 0; i < static_cast<size_t>(ServiceId::kCount); ++i) {
    services_.emplace_back(static_cast<ServiceId>(i), config_);
  }
}

ServiceSupervisor & DegradationSupervisor::service(ServiceId id)
{
  return services_[static_cast<size_t>(id)];
}

const ServiceSupervisor & DegradationSupervisor::service(ServiceId id) const
{
  return services_[static_cast<size_t>(id)];
}

std::vector<ServiceStatus> DegradationSupervisor::statuses() const
{
  std::vector<ServiceStatus> out;
  out.reserve(static_cast<size_t>(ServiceId::kCount));
  for (const auto & supervisor : services_) {
    out.push_back(supervisor.status());
  }
  return out;
}

std::vector<DegradedReason> DegradationSupervisor::degraded_reasons() const
{
  std::vector<DegradedReason> out;
  for (const auto & supervisor : services_) {
    if (supervisor.degraded()) {
      out.push_back(supervisor.reason());
    }
  }
  return out;
}

bool DegradationSupervisor::apply_action(
  const std::string & action, ServiceId target_service, int64_t now_ns,
  std::string & error)
{
  error.clear();
  if (action != "hold" && action != "retry" && action != "auto") {
    error = "unknown media action: " + action;
    return false;
  }
  const auto apply_one = [&](ServiceSupervisor & supervisor) {
      if (action == "hold") {
        supervisor.hold();
      } else if (action == "retry") {
        supervisor.request_retry(now_ns);
      } else {
        supervisor.auto_recover(now_ns);
      }
    };
  if (target_service != ServiceId::kCount) {
    ServiceSupervisor & supervisor = service(target_service);
    if (action != "auto" && !supervisor.has_reason()) {
      error = std::string("service not degraded: ") +
        service_id_name(target_service);
      return false;
    }
    apply_one(supervisor);
    return true;
  }
  bool any = false;
  for (auto & supervisor : services_) {
    if (supervisor.has_reason()) {
      apply_one(supervisor);
      any = true;
    }
  }
  if (!any && action != "auto") {
    error = "no degraded service to act on";
    return false;
  }
  return true;
}

std::vector<std::pair<std::string, std::string>> DegradationSupervisor::diagnostic_fields() const
{
  std::vector<std::pair<std::string, std::string>> fields;
  fields.reserve(16);
  for (size_t i = 0; i < static_cast<size_t>(ServiceId::kCount); ++i) {
    fields.emplace_back(
      std::string("degrade.services.") + service_id_name(static_cast<ServiceId>(i)),
      service_status_name(services_[i].status()));
  }
  const std::vector<DegradedReason> reasons = degraded_reasons();
  fields.emplace_back("degrade.count", std::to_string(reasons.size()));
  for (size_t i = 0; i < reasons.size(); ++i) {
    const std::string prefix = "degrade." + std::to_string(i) + ".";
    fields.emplace_back(prefix + "reason", reasons[i].reason);
    fields.emplace_back(prefix + "service", reasons[i].service);
    fields.emplace_back(prefix + "since_ts", std::to_string(reasons[i].since_ts));
    fields.emplace_back(prefix + "last_error", reasons[i].last_error);
    fields.emplace_back(prefix + "recovery_action", reasons[i].recovery_action);
    fields.emplace_back(prefix + "manual_hold", reasons[i].manual_hold ? "true" : "false");
  }
  return fields;
}
}  // namespace robot_webrtc::common
