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
#include <gtest/gtest.h>

#include <string>
#include <utility>
#include <vector>

#include "robot_webrtc/common/fallback/degradation.hpp"
#include "robot_webrtc/common/fallback/system_service.hpp"

namespace
{
using robot_webrtc::common::DegradationSupervisor;
using robot_webrtc::common::FallbackConfig;
using robot_webrtc::common::ServiceId;
using robot_webrtc::common::ServiceStatus;
using robot_webrtc::common::ServiceSupervisor;

constexpr int64_t kMs = 1'000'000LL;
constexpr int64_t kSecond = 1'000'000'000LL;

TEST(DegradationSupervisor, ServiceNamesCoverRequiredStages)
{
  const std::vector<std::string> expected = {
    "capture", "isp", "rga", "eis", "mpp", "rknn", "audio", "webrtc"};
  for (size_t i = 0; i < expected.size(); ++i) {
    const ServiceId id = static_cast<ServiceId>(i);
    EXPECT_EQ(robot_webrtc::common::service_id_name(id), expected[i]);
    ServiceId parsed = ServiceId::kCapture;
    EXPECT_TRUE(robot_webrtc::common::parse_service_id(expected[i], parsed));
    EXPECT_EQ(parsed, id);
  }
}

TEST(ServiceSupervisor, DegradeRecordsReasonAndProbesAfterThirtySeconds)
{
  ServiceSupervisor supervisor(ServiceId::kMpp);
  supervisor.mark_degraded(
    "encode_sw_fallback", "MPP init failed", "probe MPP primary", 0, 1000);
  EXPECT_EQ(supervisor.status(), ServiceStatus::kDegraded);
  ASSERT_TRUE(supervisor.has_reason());
  EXPECT_EQ(supervisor.reason().reason, "encode_sw_fallback");
  EXPECT_EQ(supervisor.reason().service, "mpp");
  EXPECT_EQ(supervisor.reason().since_ts, 1000);
  EXPECT_EQ(supervisor.reason().last_error, "MPP init failed");
  EXPECT_EQ(supervisor.reason().recovery_action, "probe MPP primary");
  EXPECT_FALSE(supervisor.probe_due(30 * kSecond - 1));
  EXPECT_TRUE(supervisor.probe_due(30 * kSecond));
}

TEST(ServiceSupervisor, ProbeFailureBacksOffExponentiallyToFiveMinutes)
{
  ServiceSupervisor supervisor(ServiceId::kCapture);
  supervisor.mark_degraded(
    "capture_v4l2_mmap", "DQBUF error", "probe DMABUF", 0, 10);
  int64_t now = 30 * kSecond;
  EXPECT_TRUE(supervisor.probe_due(now));
  supervisor.record_probe_failed(now, "still failing");
  EXPECT_EQ(supervisor.reason().last_error, "still failing");
  EXPECT_FALSE(supervisor.probe_due(now + 60 * kSecond - 1));
  EXPECT_TRUE(supervisor.probe_due(now + 60 * kSecond));
  now += 60 * kSecond;
  supervisor.record_probe_failed(now, "still failing 2");
  EXPECT_FALSE(supervisor.probe_due(now + 120 * kSecond - 1));
  now += 120 * kSecond;
  supervisor.record_probe_failed(now, "still failing 3");
  EXPECT_FALSE(supervisor.probe_due(now + 240 * kSecond - 1));
  now += 240 * kSecond;
  supervisor.record_probe_failed(now, "still failing 4");
  EXPECT_FALSE(supervisor.probe_due(now + 300 * kSecond - 1));
  EXPECT_TRUE(supervisor.probe_due(now + 300 * kSecond));
}

TEST(ServiceSupervisor, RecoveryNeedsTwoHealthyWindowsSpacedOneSecond)
{
  ServiceSupervisor supervisor(ServiceId::kMpp);
  supervisor.mark_degraded("encode_sw_fallback", "mpp failed", "probe", 0, 1);
  EXPECT_FALSE(supervisor.record_primary_healthy(10 * kSecond));
  EXPECT_FALSE(supervisor.record_primary_healthy(10 * kSecond + 500 * kMs));
  EXPECT_TRUE(supervisor.record_primary_healthy(11 * kSecond + 1));
  EXPECT_EQ(supervisor.status(), ServiceStatus::kOk);
  EXPECT_FALSE(supervisor.has_reason());
}

TEST(ServiceSupervisor, SameReasonKeepsSinceTsButNewReasonResetsIt)
{
  ServiceSupervisor supervisor(ServiceId::kAudio);
  supervisor.mark_degraded("audio_plughw", "hw busy", "probe hw", 0, 100);
  supervisor.mark_degraded("audio_plughw", "hw still busy", "probe hw", 5 * kSecond, 500);
  EXPECT_EQ(supervisor.reason().since_ts, 100);
  EXPECT_EQ(supervisor.reason().last_error, "hw still busy");
  supervisor.mark_degraded("audio_disabled", "unplugged", "reopen", 6 * kSecond, 600);
  EXPECT_EQ(supervisor.reason().since_ts, 600);
  EXPECT_EQ(supervisor.reason().reason, "audio_disabled");
}

TEST(ServiceSupervisor, ManualHoldPausesAutomaticProbeAndRecovery)
{
  ServiceSupervisor supervisor(ServiceId::kRga);
  supervisor.mark_degraded("rga_cpu_fallback", "rga timeout", "probe RGA", 0, 50);
  supervisor.hold();
  EXPECT_FALSE(supervisor.probe_due(1000 * kSecond));
  EXPECT_FALSE(supervisor.record_primary_healthy(10 * kSecond));
  EXPECT_EQ(supervisor.status(), ServiceStatus::kDegraded);
  EXPECT_TRUE(supervisor.reason().manual_hold);
  supervisor.request_retry(20 * kSecond);
  EXPECT_TRUE(supervisor.probe_due(20 * kSecond));
  EXPECT_FALSE(supervisor.record_primary_healthy(20 * kSecond));
  EXPECT_TRUE(supervisor.record_primary_healthy(21 * kSecond));
  EXPECT_EQ(supervisor.status(), ServiceStatus::kOk);
  EXPECT_FALSE(supervisor.manual_hold());
}

TEST(DegradationSupervisor, DisabledStatusStillEmitsReasonAndManualActionCanResume)
{
  DegradationSupervisor supervisor;
  supervisor.service(ServiceId::kAudio).mark_degraded(
    "audio_disabled", "device gone", "reopen", ServiceStatus::kDisabled, 0, 123);
  EXPECT_EQ(supervisor.statuses()[static_cast<size_t>(ServiceId::kAudio)],
    ServiceStatus::kDisabled);
  const auto reasons = supervisor.degraded_reasons();
  ASSERT_EQ(reasons.size(), 1u);
  EXPECT_EQ(reasons[0].reason, "audio_disabled");
  std::string error;
  EXPECT_TRUE(supervisor.apply_action("hold", ServiceId::kAudio, kSecond, error));
  EXPECT_TRUE(supervisor.service(ServiceId::kAudio).manual_hold());
  EXPECT_TRUE(supervisor.apply_action("auto", ServiceId::kAudio, 2 * kSecond, error));
  EXPECT_FALSE(supervisor.service(ServiceId::kAudio).manual_hold());
  EXPECT_FALSE(supervisor.apply_action("bogus", ServiceId::kAudio, 2 * kSecond, error));
  EXPECT_FALSE(supervisor.apply_action("retry", ServiceId::kMpp, 2 * kSecond, error));
}

TEST(DegradationSupervisor, DiagnosticFieldsCarryServicesAndEntries)
{
  DegradationSupervisor supervisor;
  supervisor.service(ServiceId::kEis).mark_degraded(
    "eis_bypassed", "imu dropped", "probe EIS", 0, 2026);
  const auto fields = supervisor.diagnostic_fields();
  const auto find = [&fields](const std::string & key) {
      for (const auto & entry : fields) {
        if (entry.first == key) {
          return entry.second;
        }
      }
      return std::string();
    };
  EXPECT_EQ(find("degrade.services.capture"), "ok");
  EXPECT_EQ(find("degrade.services.eis"), "degraded");
  EXPECT_EQ(find("degrade.count"), "1");
  EXPECT_EQ(find("degrade.0.reason"), "eis_bypassed");
  EXPECT_EQ(find("degrade.0.service"), "eis");
  EXPECT_EQ(find("degrade.0.since_ts"), "2026");
  EXPECT_EQ(find("degrade.0.last_error"), "imu dropped");
  EXPECT_EQ(find("degrade.0.recovery_action"), "probe EIS");
  EXPECT_EQ(find("degrade.0.manual_hold"), "false");
}

TEST(DegradationCommand, ParsesValidatedActionsAndTargets)
{
  using robot_webrtc::common::DegradationActionCommand;
  using robot_webrtc::common::parse_degradation_command;
  DegradationActionCommand command;
  EXPECT_TRUE(parse_degradation_command(
    "{\"action\":\"retry\",\"service\":\"mpp\"}", command));
  EXPECT_EQ(command.action, "retry");
  EXPECT_EQ(command.target, "mpp");
  EXPECT_TRUE(parse_degradation_command(
    "{\"action\":\"auto\"}", command));
  EXPECT_EQ(command.target, "all");
  EXPECT_TRUE(parse_degradation_command(
    "{\"action\":\"hold\",\"target\":\"capture\"}", command));
  EXPECT_EQ(command.target, "capture");
  EXPECT_FALSE(parse_degradation_command(
    "{\"action\":\"stop\",\"target\":\"mpp\"}", command));
  EXPECT_FALSE(parse_degradation_command(
    "{\"action\":\"hold\",\"target\":\"can0\"}", command));
  EXPECT_FALSE(parse_degradation_command("not json", command));
}

TEST(SystemService, ValidatesServiceTokensAndProcessLookup)
{
  using robot_webrtc::common::process_running_by_name;
  using robot_webrtc::common::safe_service_token;
  EXPECT_TRUE(safe_service_token("rkaiq_3A.service"));
  EXPECT_FALSE(safe_service_token(""));
  EXPECT_FALSE(safe_service_token("rkaiq;rm -rf /"));
  EXPECT_TRUE(process_running_by_name(""));
#if defined(__linux__)
  EXPECT_FALSE(process_running_by_name("t22_definitely_missing_process"));
#else
  EXPECT_TRUE(process_running_by_name("t22_definitely_missing_process"));
#endif
}
}  // namespace
