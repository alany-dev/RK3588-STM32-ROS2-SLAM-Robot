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
#pragma once

#include <cstdint>
#include <string>
#include <utility>
#include <vector>

// Unified degradation vocabulary and recovery policy for the AV stages
// (ticket 22).  The supervisor is ROS-free: each stage reports primary-path
// failures/successes and the AV node performs the actual switch.  Recovery
// probes are scheduled every 30 s by default with exponential backoff up to
// 300 s; returning to the primary path requires consecutive healthy windows.
// Manual hold/retry/auto actions pause automatic switchback until released.
namespace robot_webrtc::common
{
enum class ServiceId
{
  kCapture = 0,
  kIsp,
  kRga,
  kEis,
  kMpp,
  kRknn,
  kAudio,
  kWebrtc,
  kCount,
};

const char * service_id_name(ServiceId id);
bool parse_service_id(const std::string & text, ServiceId & out);

enum class ServiceStatus
{
  kOk = 0,
  kDegraded,
  kDisabled,
};

const char * service_status_name(ServiceStatus status);

struct DegradedReason
{
  // Stable enum code from the fallback design (for example
  // capture_v4l2_mmap, isp_3a_unavailable, rga_cpu_fallback, eis_bypassed,
  // encode_sw_fallback, ai_disabled, audio_plughw, audio_disabled, av_offline,
  // data_offline).
  std::string reason;
  // Service key the reason belongs to (capture, isp, rga, eis, mpp, rknn,
  // audio, webrtc).
  std::string service;
  // Unix epoch milliseconds when the degradation began.
  int64_t since_ts = 0;
  std::string last_error;
  std::string recovery_action;
  bool manual_hold = false;
};

// `hold|retry|auto` command targeting all stages or one service.  The wire
// payload is {"action":...,"service"|"target":"all|<stage>"}.
struct DegradationActionCommand
{
  std::string action;
  std::string target = "all";
};

bool parse_degradation_command(
  const std::string & payload, DegradationActionCommand & out);

struct FallbackConfig
{
  // Probe interval while degraded; doubles on every failed probe up to the cap.
  int64_t probe_interval_ns = 30'000'000'000LL;
  int64_t probe_max_backoff_ns = 300'000'000'000LL;
  // Consecutive successful healthy observations needed to switch back.
  int healthy_windows = 2;
  // Minimum spacing between two healthy observations (the recovery window).
  int64_t healthy_window_spacing_ns = 1'000'000'000LL;
};

bool valid_fallback_config(const FallbackConfig & config, std::string & error);

// State machine for one service.  All methods take caller-supplied monotonic
// nanoseconds (for timers) or epoch milliseconds (for since_ts), so tests are
// deterministic.
class ServiceSupervisor
{
public:
  explicit ServiceSupervisor(
    ServiceId id, FallbackConfig config = FallbackConfig());

  ServiceId id() const {return id_;}

  // Primary path is healthy and in use.
  void mark_ok(int64_t now_ns);
  // Intentionally disabled by configuration: no degradation reason.
  void mark_disabled_clean();
  // Unavailable/degraded with a reason entry.  If the service is already in
  // the same reason/status, since_ts is preserved and the error/action text is
  // refreshed; a different reason starts a new degradation interval.
  void mark_degraded(
    const std::string & reason, const std::string & error,
    const std::string & recovery_action, int64_t now_ns, int64_t epoch_ms);
  void mark_degraded(
    const std::string & reason, const std::string & error,
    const std::string & recovery_action, ServiceStatus status,
    int64_t now_ns, int64_t epoch_ms);

  ServiceStatus status() const {return status_;}
  bool degraded() const
  {
    return status_ != ServiceStatus::kOk && have_reason_;
  }
  bool has_reason() const {return have_reason_;}

  // True when the owner should attempt a primary-path probe now.
  bool probe_due(int64_t now_ns) const;
  // A probe attempt failed: record the error and double the probe backoff.
  void record_probe_failed(int64_t now_ns, const std::string & error);
  // The primary path produced a healthy observation.  Returns true when the
  // service recovered to ok (marks status ok and clears the reason).
  bool record_primary_healthy(int64_t now_ns);

  // Manual actions.  hold pauses automatic probes/switchback until auto().
  // retry sets the pause and requests one immediate probe; auto clears both.
  void hold();
  void request_retry(int64_t now_ns);
  void auto_recover(int64_t now_ns);
  bool manual_hold() const {return manual_hold_;}

  const DegradedReason & reason() const {return reason_;}

private:
  bool should_count_healthy(int64_t now_ns) const;

  ServiceId id_;
  FallbackConfig config_;
  ServiceStatus status_ = ServiceStatus::kOk;
  bool have_reason_ = false;
  DegradedReason reason_;
  bool manual_hold_ = false;
  bool manual_retry_ = false;
  bool probe_scheduled_ = false;
  int64_t next_probe_ns_ = 0;
  int64_t probe_backoff_ns_ = 30'000'000'000LL;
  int healthy_count_ = 0;
  int64_t last_healthy_ns_ = 0;
};

class DegradationSupervisor
{
public:
  explicit DegradationSupervisor(FallbackConfig config = FallbackConfig());

  ServiceSupervisor & service(ServiceId id);
  const ServiceSupervisor & service(ServiceId id) const;

  std::vector<ServiceStatus> statuses() const;
  std::vector<DegradedReason> degraded_reasons() const;

  // action: "hold", "retry" or "auto"; service: one stage or kCount for all.
  bool apply_action(
    const std::string & action, ServiceId target_service, int64_t now_ns,
    std::string & error);

  // Diagnostics key/value encoding shared by AV and Data:
  //   degrade.services.<name>            = ok|degraded|disabled
  //   degrade.count                      = N
  //   degrade.<i>.reason|service|since_ts|last_error|recovery_action|manual_hold
  std::vector<std::pair<std::string, std::string>> diagnostic_fields() const;

private:
  FallbackConfig config_;
  std::vector<ServiceSupervisor> services_;
};
}  // namespace robot_webrtc::common
