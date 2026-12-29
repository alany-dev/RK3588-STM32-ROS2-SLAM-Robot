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

#include <unistd.h>

#include <cstdio>
#include <fstream>
#include <memory>
#include <string>
#include <vector>

#include "eis_test_support.hpp"
#include "robot_webrtc/av/eis/eis_diagnostics.hpp"
#include "robot_webrtc/av/eis/eis_stage.hpp"

namespace
{
using robot_webrtc::av::CaptureMetaParams;
using robot_webrtc::av::EisStage;
using robot_webrtc::av::EisStageConfig;
using robot_webrtc::av::FrameLease;
using robot_webrtc::av::FrameMeta;
using robot_webrtc::av::FramePool;
using robot_webrtc::av::FramePoolStats;
using robot_webrtc::av::ImuReadResult;
using robot_webrtc::av::ImuSample;
using robot_webrtc::av::ImuSource;
using robot_webrtc::av::WarpBackend;
using robot_webrtc::av::make_capture_meta;

class FakeImuSource : public ImuSource
{
public:
  int64_t next_ts_ns = 1'000'000'000LL;
  int64_t sample_period_ns = 1'700'000LL;
  int64_t current_now_ns = 0;
  double gyro_dps[3] = {0.0, 0.0, 0.0};
  bool opened = false;
  bool open_fail = false;
  bool silent = false;
  int read_errors = 0;
  int open_calls = 0;

  bool open(std::string & error) override
  {
    open_calls++;
    if (open_fail) {
      error = "fake imu open failure";
      return false;
    }
    opened = true;
    return true;
  }
  void close() override {opened = false;}
  bool is_open() const override {return opened;}
  ImuReadResult read(ImuSample & sample, std::string & error) override
  {
    if (read_errors > 0) {
      read_errors--;
      error = "fake imu read failure";
      return ImuReadResult::kError;
    }
    if (silent || next_ts_ns > current_now_ns) {
      return ImuReadResult::kNoData;
    }
    sample = ImuSample{};
    sample.ts_mono_ns = next_ts_ns;
    sample.gyro_dps[0] = gyro_dps[0];
    sample.gyro_dps[1] = gyro_dps[1];
    sample.gyro_dps[2] = gyro_dps[2];
    next_ts_ns += sample_period_ns;
    return ImuReadResult::kSample;
  }

  void resume_at(int64_t now_ns)
  {
    silent = false;
    if (next_ts_ns < now_ns) {
      next_ts_ns = now_ns - 5 * sample_period_ns;
    }
  }
};

class FakeWarpBackend : public WarpBackend
{
public:
  bool fail_init = false;
  bool fail_warp = false;
  bool initialized = false;
  int init_calls = 0;
  int warp_calls = 0;
  int shutdown_calls = 0;

  const char * name() const override {return "fake";}
  bool init(std::string & error) override
  {
    init_calls++;
    if (fail_init) {
      error = "fake gpu init failure";
      initialized = false;
      return false;
    }
    initialized = true;
    return true;
  }
  bool warp(const robot_webrtc::av::EisWarpRequest & request, std::string & error) override
  {
    warp_calls++;
    if (!initialized) {
      error = "fake backend not initialized";
      return false;
    }
    if (fail_warp) {
      error = "fake gpu warp failure";
      return false;
    }
    uint8_t * output = static_cast<uint8_t *>(request.output.data());
    if (output != nullptr) {
      output[0] = 0xA5;
    }
    return true;
  }
  void shutdown() override
  {
    shutdown_calls++;
    initialized = false;
  }
};

struct Clock
{
  int64_t now = 0;
};

EisStageConfig base_config(const std::string & calibration_file)
{
  EisStageConfig config;
  config.enabled = true;
  config.calibration_file = calibration_file;
  config.dma_heap = "";
  config.output_buffers = 3;
  config.min_imu_rate_hz = 200.0;
  config.imu_timeout_ns = 200'000'000;
  config.imu_max_sample_gap_ns = 20'000'000;
  config.imu_reopen_interval_ns = 1'000'000'000;
  config.recovery_stable_ns = 0;
  config.gpu_retry_ns = 0;
  config.calibration_reload_ns = 0;
  config.stabilization_tau_s = 0.5;
  config.warp_rows = 9;
  config.gpu_enabled = true;
  return config;
}

std::unique_ptr<EisStage> make_stage(
  EisStageConfig config, Clock & clock, FakeImuSource ** imu_out,
  FakeWarpBackend ** gpu_out)
{
  auto stage = std::make_unique<EisStage>(config, [&clock]() {return clock.now;});
  auto imu = std::make_unique<FakeImuSource>();
  *imu_out = imu.get();
  stage->set_imu_source(std::move(imu));
  auto gpu = std::make_unique<FakeWarpBackend>();
  *gpu_out = gpu.get();
  stage->set_warp_backend(std::move(gpu));
  std::string error;
  EXPECT_TRUE(stage->configure(error)) << error;
  return stage;
}

void pump_imu(EisStage & stage, FakeImuSource & imu, int64_t now_ns)
{
  imu.current_now_ns = now_ns;
  int guard = 0;
  while (stage.poll_imu_once(now_ns) && guard++ < 200000) {
  }
}

struct RawFrame
{
  FramePool pool;
  std::vector<uint8_t> buffer;
  FrameMeta meta;

  RawFrame()
  : pool(1, "capture")
  {
    CaptureMetaParams params;
    params.frame_id = 1;
    params.sequence = 1;
    params.capture_ts_mono_ns = 1'500'000'000LL;
    params.clock_offset_ns = 0;
    params.width = 1920;
    params.height = 1080;
    params.stride = 1920;
    params.aligned_height = 1088;
    params.buffer_bytes = 1920u * 1088u * 3 / 2;
    params.uv_offset = 1920u * 1088u;
    params.ros_frame_id = "mix415_optical_frame";
    params.camera_model = "imx415_cam0";
    params.calibration_version = "test-calib-1";
    meta = make_capture_meta(params);
    buffer.assign(meta.buffer_bytes, 0);
    pool.set_buffer(0, -1, buffer.data(), buffer.size());
  }

  FrameLease begin(
    uint64_t frame_id, int64_t sof_ns, const std::string & version = "test-calib-1")
  {
    FrameMeta frame_meta = meta;
    frame_meta.frame_id = frame_id;
    frame_meta.sequence = frame_id + 100;
    frame_meta.capture_ts_mono_ns = sof_ns;
    frame_meta.ros_stamp_ns = sof_ns;
    frame_meta.calibration_version = version;
    frame_meta.eis.calibration_version = version;
    return pool.begin_frame(0, frame_meta, "capture", sof_ns);
  }
};

struct Received
{
  FrameMeta meta;
  void * data = nullptr;
  int64_t now_ns = 0;
};

struct ConsumerCapture
{
  std::vector<Received> frames;
  FrameLease last_lease;

  void attach(EisStage & stage)
  {
    stage.add_consumer(
      [this](const FrameLease & lease, int64_t now_ns) {
        Received frame;
        frame.meta = lease.meta();
        frame.data = lease.data();
        frame.now_ns = now_ns;
        frames.push_back(std::move(frame));
      });
  }
};

bool process_frame(
  EisStage & stage, RawFrame & raw, FakeImuSource & imu, int64_t now_ns,
  uint64_t frame_id, int64_t sof_ns, const std::string & version = "test-calib-1")
{
  pump_imu(stage, imu, now_ns);
  FrameLease lease = raw.begin(frame_id, sof_ns, version);
  const bool ok = stage.process_once(lease, now_ns);
  return ok;
}

TEST(EisStage, ActivePathProducesStabilizedNv12WithTraceableMeta)
{
  const std::string path = robot_webrtc::av::test::write_temp_file(
    robot_webrtc::av::test::complete_calibration_json());
  ASSERT_FALSE(path.empty());
  Clock clock;
  FakeImuSource * imu = nullptr;
  FakeWarpBackend * gpu = nullptr;
  auto stage = make_stage(base_config(path), clock, &imu, &gpu);
  ConsumerCapture consumer;
  consumer.attach(*stage);
  RawFrame raw;
  const int64_t sof = 1'500'000'000LL;
  const int64_t now = sof + 20'000'000LL;
  ASSERT_TRUE(process_frame(*stage, raw, *imu, now, 7, sof));
  ASSERT_EQ(consumer.frames.size(), 1u);
  const FrameMeta & meta = consumer.frames.front().meta;
  EXPECT_EQ(meta.frame_id, 7u);
  EXPECT_EQ(meta.sequence, 107u);
  EXPECT_EQ(meta.capture_ts_mono_ns, sof);
  EXPECT_EQ(meta.width, 1536u);
  EXPECT_EQ(meta.height, 864u);
  EXPECT_EQ(meta.stride, 1536u);
  EXPECT_EQ(meta.aligned_height, 864u);
  EXPECT_EQ(meta.uv_offset, 1536u * 864u);
  EXPECT_EQ(meta.buffer_bytes, 1536u * 864u * 3 / 2);
  EXPECT_TRUE(meta.crop == (robot_webrtc::av::CropRect{0, 0, 1536, 864}));
  EXPECT_TRUE(meta.eis.valid);
  EXPECT_TRUE(meta.eis.source_crop == (robot_webrtc::av::CropRect{192, 108, 1536, 864}));
  EXPECT_EQ(meta.eis.calibration_version, "test-calib-1");
  EXPECT_EQ(meta.calibration_version, "test-calib-1");
  EXPECT_EQ(meta.eis.lookahead_frames, 0u);
  EXPECT_EQ(meta.eis.warp_rows, 9u);
  EXPECT_FLOAT_EQ(meta.eis.k_stab[2], 768.0f);
  EXPECT_FLOAT_EQ(meta.eis.k_stab[5], 432.0f);
  EXPECT_GT(meta.eis.imu_rate_hz, 200.0);
  EXPECT_NEAR(static_cast<double>(meta.eis.imu_sample_ts_mono_ns), 1.5e9, 5e6);
  EXPECT_EQ(meta.eis_done_ts_mono_ns, now);
  EXPECT_EQ(static_cast<uint8_t *>(consumer.frames.front().data)[0], 0xA5);
  EXPECT_EQ(gpu->warp_calls, 1);
  EXPECT_EQ(raw.pool.free_slots(), 1u);
  const auto status = stage->status(now);
  EXPECT_TRUE(status.controller.active);
  EXPECT_TRUE(status.last_frame_stabilized);
  EXPECT_TRUE(status.output_ready);
  EXPECT_EQ(status.output_width, 1536u);
  EXPECT_EQ(status.output_height, 864u);
  EXPECT_EQ(stage->output_pool_stats().slots_free, 3u);
  const auto stats = stage->stats();
  EXPECT_EQ(stats.frames_active, 1u);
  EXPECT_EQ(stats.frames_bypass, 0u);
}

TEST(EisStage, MissingCalibrationBypassesWithUnwarpedRawFrame)
{
  Clock clock;
  FakeImuSource * imu = nullptr;
  FakeWarpBackend * gpu = nullptr;
  auto stage = make_stage(base_config(""), clock, &imu, &gpu);
  ConsumerCapture consumer;
  consumer.attach(*stage);
  RawFrame raw;
  const int64_t sof = 1'500'000'000LL;
  ASSERT_TRUE(process_frame(*stage, raw, *imu, sof + 20'000'000LL, 3, sof));
  ASSERT_EQ(consumer.frames.size(), 1u);
  const FrameMeta & meta = consumer.frames.front().meta;
  EXPECT_EQ(meta.frame_id, 3u);
  EXPECT_EQ(meta.width, 1920u);
  EXPECT_EQ(meta.height, 1080u);
  EXPECT_FALSE(meta.eis.valid);
  EXPECT_EQ(consumer.frames.front().data, raw.buffer.data());
  EXPECT_EQ(gpu->init_calls, 0);
  const auto status = stage->status(sof + 20'000'000LL);
  EXPECT_FALSE(status.controller.active);
  EXPECT_EQ(
    status.controller.reason,
    robot_webrtc::av::EisBypassReason::kCalibrationFileMissing);
  EXPECT_FALSE(status.last_frame_stabilized);
  EXPECT_EQ(stage->stats().frames_bypass, 1u);
  EXPECT_EQ(raw.pool.free_slots(), 1u);
}

TEST(EisStage, GpuFailureBypassesThenRetriesAndRecovers)
{
  const std::string path = robot_webrtc::av::test::write_temp_file(
    robot_webrtc::av::test::complete_calibration_json());
  Clock clock;
  FakeImuSource * imu = nullptr;
  FakeWarpBackend * gpu = nullptr;
  EisStageConfig config = base_config(path);
  config.gpu_retry_ns = 500'000'000LL;
  auto stage = make_stage(config, clock, &imu, &gpu);
  gpu->fail_init = true;
  ConsumerCapture consumer;
  consumer.attach(*stage);
  RawFrame raw;
  int64_t sof = 1'500'000'000LL;
  ASSERT_TRUE(process_frame(*stage, raw, *imu, sof + 20'000'000LL, 1, sof));
  ASSERT_EQ(consumer.frames.size(), 1u);
  EXPECT_FALSE(consumer.frames[0].meta.eis.valid);
  EXPECT_EQ(consumer.frames[0].meta.width, 1920u);
  EXPECT_EQ(stage->status(sof + 20'000'000LL).last_frame_reason, "gpu_init_failed");
  EXPECT_EQ(stage->stats().gpu_init_failures, 1u);

  // Retry after cooldown succeeds and the next frame is stabilized.
  gpu->fail_init = false;
  sof += 600'000'000LL;
  ASSERT_TRUE(process_frame(*stage, raw, *imu, sof + 20'000'000LL, 2, sof));
  ASSERT_EQ(consumer.frames.size(), 2u);
  EXPECT_TRUE(consumer.frames[1].meta.eis.valid);
  EXPECT_EQ(consumer.frames[1].meta.frame_id, 2u);
  EXPECT_EQ(gpu->init_calls, 2);
  EXPECT_TRUE(stage->status(sof + 20'000'000LL).gpu_available);

  // A warp failure falls back to the raw frame immediately and re-inits later.
  gpu->fail_warp = true;
  sof += 33'333'333LL;
  ASSERT_TRUE(process_frame(*stage, raw, *imu, sof + 20'000'000LL, 3, sof));
  ASSERT_EQ(consumer.frames.size(), 3u);
  EXPECT_FALSE(consumer.frames[2].meta.eis.valid);
  EXPECT_EQ(stage->status(sof + 20'000'000LL).last_frame_reason, "gpu_warp_failed");
  EXPECT_EQ(stage->stats().warp_failures, 1u);
  EXPECT_FALSE(stage->status(sof + 20'000'000LL).gpu_available);

  gpu->fail_warp = false;
  sof += 600'000'000LL;
  ASSERT_TRUE(process_frame(*stage, raw, *imu, sof + 20'000'000LL, 4, sof));
  ASSERT_EQ(consumer.frames.size(), 4u);
  EXPECT_TRUE(consumer.frames[3].meta.eis.valid);
  EXPECT_EQ(consumer.frames[3].meta.frame_id, 4u);
  EXPECT_GE(stage->stats().transitions_to_active, 2u);
  EXPECT_GE(stage->stats().transitions_to_bypass, 1u);
}

TEST(EisStage, ImuDropoutBypassesAndRecoversAfterStableWindow)
{
  const std::string path = robot_webrtc::av::test::write_temp_file(
    robot_webrtc::av::test::complete_calibration_json());
  Clock clock;
  FakeImuSource * imu = nullptr;
  FakeWarpBackend * gpu = nullptr;
  EisStageConfig config = base_config(path);
  config.recovery_stable_ns = 400'000'000LL;
  auto stage = make_stage(config, clock, &imu, &gpu);
  ConsumerCapture consumer;
  consumer.attach(*stage);
  RawFrame raw;
  int64_t sof = 1'500'000'000LL;
  // Healthy long enough to pass the 400 ms recovery window.
  ASSERT_TRUE(process_frame(*stage, raw, *imu, sof + 20'000'000LL, 1, sof));
  EXPECT_FALSE(consumer.frames.back().meta.eis.valid);
  sof += 500'000'000LL;
  ASSERT_TRUE(process_frame(*stage, raw, *imu, sof + 20'000'000LL, 2, sof));
  EXPECT_TRUE(consumer.frames.back().meta.eis.valid);

  // IMU goes silent; the frame falls back to unwarped output.
  imu->silent = true;
  sof += 400'000'000LL;
  ASSERT_TRUE(process_frame(*stage, raw, *imu, sof + 20'000'000LL, 3, sof));
  EXPECT_FALSE(consumer.frames.back().meta.eis.valid);
  EXPECT_EQ(stage->status(sof + 20'000'000LL).last_frame_reason, "imu_dropped");

  // Resume sampling: recovery needs healthy rate plus the stable window again.
  imu->resume_at(sof + 20'000'000LL);
  sof += 600'000'000LL;
  ASSERT_TRUE(process_frame(*stage, raw, *imu, sof + 20'000'000LL, 4, sof));
  EXPECT_FALSE(consumer.frames.back().meta.eis.valid);
  EXPECT_EQ(stage->status(sof + 20'000'000LL).last_frame_reason, "recovering");
  sof += 450'000'000LL;
  ASSERT_TRUE(process_frame(*stage, raw, *imu, sof + 20'000'000LL, 5, sof));
  EXPECT_TRUE(consumer.frames.back().meta.eis.valid);
}

TEST(EisStage, ManualHoldKeepsBypassUntilAutoReleasesIt)
{
  const std::string path = robot_webrtc::av::test::write_temp_file(
    robot_webrtc::av::test::complete_calibration_json());
  Clock clock;
  FakeImuSource * imu = nullptr;
  FakeWarpBackend * gpu = nullptr;
  EisStageConfig config = base_config(path);
  config.recovery_stable_ns = 400'000'000LL;
  auto stage = make_stage(config, clock, &imu, &gpu);
  ConsumerCapture consumer;
  consumer.attach(*stage);
  RawFrame raw;
  int64_t sof = 1'500'000'000LL;
  ASSERT_TRUE(process_frame(*stage, raw, *imu, sof + 20'000'000LL, 1, sof));
  sof += 500'000'000LL;
  ASSERT_TRUE(process_frame(*stage, raw, *imu, sof + 20'000'000LL, 2, sof));
  EXPECT_TRUE(consumer.frames.back().meta.eis.valid);

  imu->silent = true;
  sof += 400'000'000LL;
  ASSERT_TRUE(process_frame(*stage, raw, *imu, sof + 20'000'000LL, 3, sof));
  EXPECT_FALSE(consumer.frames.back().meta.eis.valid);
  std::string error;
  EXPECT_TRUE(stage->apply_manual_action("hold", error)) << error;
  EXPECT_TRUE(stage->status(sof + 20'000'000LL).manual_hold);
  imu->resume_at(sof + 20'000'000LL);
  sof += 600'000'000LL;
  ASSERT_TRUE(process_frame(*stage, raw, *imu, sof + 20'000'000LL, 4, sof));
  EXPECT_FALSE(consumer.frames.back().meta.eis.valid);
  EXPECT_EQ(
    stage->status(sof + 20'000'000LL).last_frame_reason, "manual_hold");
  sof += 500'000'000LL;
  ASSERT_TRUE(process_frame(*stage, raw, *imu, sof + 20'000'000LL, 5, sof));
  EXPECT_FALSE(consumer.frames.back().meta.eis.valid);
  EXPECT_EQ(
    stage->status(sof + 20'000'000LL).last_frame_reason, "manual_hold");

  EXPECT_TRUE(stage->apply_manual_action("auto", error)) << error;
  sof += 100'000'000LL;
  ASSERT_TRUE(process_frame(*stage, raw, *imu, sof + 20'000'000LL, 6, sof));
  EXPECT_FALSE(consumer.frames.back().meta.eis.valid);
  EXPECT_EQ(
    stage->status(sof + 20'000'000LL).last_frame_reason, "recovering");
  sof += 450'000'000LL;
  ASSERT_TRUE(process_frame(*stage, raw, *imu, sof + 20'000'000LL, 7, sof));
  EXPECT_TRUE(consumer.frames.back().meta.eis.valid);
  EXPECT_FALSE(stage->status(sof + 20'000'000LL).manual_hold);
  EXPECT_TRUE(stage->status(sof + 20'000'000LL).controller.active);
}

TEST(EisStage, CalibrationVersionMismatchBypasses)
{
  const std::string path = robot_webrtc::av::test::write_temp_file(
    robot_webrtc::av::test::complete_calibration_json("test-calib-1"));
  Clock clock;
  FakeImuSource * imu = nullptr;
  FakeWarpBackend * gpu = nullptr;
  auto stage = make_stage(base_config(path), clock, &imu, &gpu);
  ConsumerCapture consumer;
  consumer.attach(*stage);
  RawFrame raw;
  const int64_t sof = 1'500'000'000LL;
  ASSERT_TRUE(process_frame(*stage, raw, *imu, sof + 20'000'000LL, 1, sof, "other-calib"));
  ASSERT_EQ(consumer.frames.size(), 1u);
  EXPECT_FALSE(consumer.frames[0].meta.eis.valid);
  EXPECT_EQ(consumer.frames[0].meta.width, 1920u);
  EXPECT_EQ(
    stage->status(sof + 20'000'000LL).last_frame_reason,
    "calibration_version_mismatch");
}

TEST(EisStage, CalibrationAppearingLaterRecoversFromBypass)
{
  const std::string path =
    "/tmp/robot_webrtc_eis_reload_" + std::to_string(static_cast<int64_t>(getpid())) +
    ".json";
  ::unlink(path.c_str());
  Clock clock;
  FakeImuSource * imu = nullptr;
  FakeWarpBackend * gpu = nullptr;
  EisStageConfig config = base_config(path);
  config.calibration_reload_ns = 300'000'000LL;
  auto stage = make_stage(config, clock, &imu, &gpu);
  ConsumerCapture consumer;
  consumer.attach(*stage);
  RawFrame raw;
  int64_t sof = 1'500'000'000LL;
  ASSERT_TRUE(process_frame(*stage, raw, *imu, sof + 20'000'000LL, 1, sof));
  EXPECT_FALSE(consumer.frames.back().meta.eis.valid);
  EXPECT_EQ(
    stage->status(sof + 20'000'000LL).controller.reason,
    robot_webrtc::av::EisBypassReason::kCalibrationFileMissing);

  {
    std::ofstream target(path);
    target << robot_webrtc::av::test::complete_calibration_json();
  }
  sof += 400'000'000LL;
  ASSERT_TRUE(process_frame(*stage, raw, *imu, sof + 20'000'000LL, 2, sof));
  EXPECT_TRUE(consumer.frames.back().meta.eis.valid);
  EXPECT_TRUE(stage->status(sof + 20'000'000LL).controller.active);
}

TEST(EisStage, BypassAndActiveSwitchingPreservesFrameSequence)
{
  const std::string path = robot_webrtc::av::test::write_temp_file(
    robot_webrtc::av::test::complete_calibration_json());
  Clock clock;
  FakeImuSource * imu = nullptr;
  FakeWarpBackend * gpu = nullptr;
  EisStageConfig config = base_config(path);
  auto stage = make_stage(config, clock, &imu, &gpu);
  ConsumerCapture consumer;
  consumer.attach(*stage);
  RawFrame raw;
  int64_t sof = 1'500'000'000LL;
  for (uint64_t frame_id = 1; frame_id <= 6; ++frame_id) {
    if (frame_id == 3) {
      gpu->fail_warp = true;
    }
    if (frame_id == 4) {
      gpu->fail_warp = false;
      gpu->fail_init = true;
    }
    if (frame_id == 6) {
      gpu->fail_init = false;
    }
    ASSERT_TRUE(
      process_frame(
        *stage, raw, *imu, sof + 20'000'000LL, frame_id, sof));
    ASSERT_EQ(stage->stats().frames_processed, frame_id);
    EXPECT_EQ(raw.pool.free_slots(), 1u);
    EXPECT_EQ(stage->output_pool_stats().slots_free, 3u);
    sof += frame_id == 3 || frame_id == 4 ? 600'000'000LL : 33'333'333LL;
  }
  ASSERT_EQ(consumer.frames.size(), 6u);
  for (size_t i = 0; i < consumer.frames.size(); ++i) {
    EXPECT_EQ(consumer.frames[i].meta.frame_id, i + 1);
    EXPECT_EQ(consumer.frames[i].meta.sequence, i + 1 + 100);
  }
  EXPECT_TRUE(consumer.frames[0].meta.eis.valid);
  EXPECT_FALSE(consumer.frames[2].meta.eis.valid);
  EXPECT_FALSE(consumer.frames[3].meta.eis.valid);
  EXPECT_TRUE(consumer.frames[5].meta.eis.valid);
}

TEST(EisStage, OfferAndProcessPendingPath)
{
  const std::string path = robot_webrtc::av::test::write_temp_file(
    robot_webrtc::av::test::complete_calibration_json());
  Clock clock;
  FakeImuSource * imu = nullptr;
  FakeWarpBackend * gpu = nullptr;
  auto stage = make_stage(base_config(path), clock, &imu, &gpu);
  ConsumerCapture consumer;
  consumer.attach(*stage);
  RawFrame raw;
  const int64_t sof = 1'500'000'000LL;
  pump_imu(*stage, *imu, sof + 20'000'000LL);
  {
    FrameLease lease = raw.begin(1, sof);
    stage->offer(lease, sof + 20'000'000LL);
  }
  EXPECT_EQ(raw.pool.free_slots(), 0u);
  EXPECT_TRUE(stage->process_pending(sof + 20'000'000LL));
  EXPECT_EQ(raw.pool.free_slots(), 1u);
  ASSERT_EQ(consumer.frames.size(), 1u);
  EXPECT_EQ(consumer.frames[0].meta.frame_id, 1u);
  EXPECT_EQ(stage->stats().frames_offered, 1u);
  EXPECT_EQ(stage->stats().dropped_backpressure, 0u);
}

TEST(EisStage, OverdueStabilizedLeaseIsQuarantinedAndObservable)
{
  const std::string path = robot_webrtc::av::test::write_temp_file(
    robot_webrtc::av::test::complete_calibration_json());
  Clock clock;
  FakeImuSource * imu = nullptr;
  FakeWarpBackend * gpu = nullptr;
  EisStageConfig config = base_config(path);
  config.output_watchdog_ns = 100'000'000LL;
  auto stage = make_stage(config, clock, &imu, &gpu);
  FrameLease held;
  stage->add_consumer(
    [&held](const FrameLease & lease, int64_t) {held = lease;});
  RawFrame raw;
  const int64_t sof = 1'500'000'000LL;
  ASSERT_TRUE(process_frame(*stage, raw, *imu, sof + 20'000'000LL, 1, sof));
  EXPECT_EQ(stage->output_pool_stats().slots_leased, 1u);
  ASSERT_TRUE(held.valid());
  stage->tick(sof + 200'000'000LL);
  const FramePoolStats stats = stage->output_pool_stats();
  EXPECT_GE(stats.overdue_leases, 1u);
  EXPECT_EQ(stats.slots_quarantined, 1u);
  held = FrameLease();
  const auto fields = robot_webrtc::av::eis_diagnostics_fields(
    stage->status(sof + 200'000'000LL), stage->stats(), stage->output_pool_stats(), "test");
  bool found_overdue = false;
  for (const auto & field : fields) {
    if (field.key == "eis.output_pool.overdue" && field.value != "0") {
      found_overdue = true;
    }
  }
  EXPECT_TRUE(found_overdue);
}

TEST(EisStage, TenMinuteThirtyFpsSoakKeepsPoolsAndMetadataStable)
{
  const std::string path = robot_webrtc::av::test::write_temp_file(
    robot_webrtc::av::test::complete_calibration_json());
  Clock clock;
  FakeImuSource * imu = nullptr;
  FakeWarpBackend * gpu = nullptr;
  EisStageConfig config = base_config(path);
  config.warp_rows = 1;
  auto stage = make_stage(config, clock, &imu, &gpu);
  imu->sample_period_ns = 5'000'000LL;  // 200 Hz
  uint64_t delivered = 0;
  uint64_t last_frame_id = 0;
  stage->add_consumer(
    [&delivered, &last_frame_id](const FrameLease & lease, int64_t) {
      if (lease.meta().frame_id > last_frame_id) {
        last_frame_id = lease.meta().frame_id;
      }
      delivered++;
    });
  RawFrame raw;
  const uint64_t frames = 18'000;  // 10 minutes at 30 fps
  int64_t sof = 1'500'000'000LL;
  for (uint64_t frame_id = 1; frame_id <= frames; ++frame_id) {
    ASSERT_TRUE(process_frame(*stage, raw, *imu, sof + 20'000'000LL, frame_id, sof))
      << "frame " << frame_id;
    ASSERT_EQ(raw.pool.free_slots(), 1u) << "frame " << frame_id;
    ASSERT_EQ(stage->output_pool_stats().slots_free, 3u) << "frame " << frame_id;
    sof += 33'333'333LL;
  }
  EXPECT_EQ(delivered, frames);
  EXPECT_EQ(last_frame_id, frames);
  const auto stats = stage->stats();
  EXPECT_EQ(stats.frames_active, frames);
  EXPECT_EQ(stats.frames_bypass, 0u);
  EXPECT_EQ(stats.plan_failures, 0u);
  EXPECT_EQ(stats.warp_failures, 0u);
  EXPECT_EQ(stage->status(sof).controller.active, true);
}
}  // namespace
