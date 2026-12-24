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

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstring>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "encode_test_support.hpp"
#include "robot_webrtc/av/perception/perception_diagnostics.hpp"
#include "robot_webrtc/av/perception/perception_stage.hpp"

namespace
{
using robot_webrtc::av::FrameLease;
using robot_webrtc::av::FrameView;
using robot_webrtc::av::InputMode;
using robot_webrtc::av::InputTransform;
using robot_webrtc::av::ModelExecutor;
using robot_webrtc::av::ModelKind;
using robot_webrtc::av::ModelSpec;
using robot_webrtc::av::PerceptionDiagnosticField;
using robot_webrtc::av::PerceptionFrameResult;
using robot_webrtc::av::PerceptionStage;
using robot_webrtc::av::PerceptionStageConfig;
using robot_webrtc::av::PerceptionStageStats;
using robot_webrtc::av::PerceptionStageStatus;
using robot_webrtc::av::RawModelOutput;
using robot_webrtc::av::RawTensor;
using robot_webrtc::av::TensorDtype;
using robot_webrtc::av::compute_input_transform;
using robot_webrtc::av::parse_core_mask_list;
using robot_webrtc::av::perception_diagnostics_fields;
using robot_webrtc::av::validate_perception_stage_config;
using robot_webrtc::av::test::TestFrameSource;
using robot_webrtc::av::test::waitUntil;

constexpr int64_t kMs = 1'000'000LL;

void update_peak(std::atomic<int> & peak, int value)
{
  int current = peak.load();
  while (value > current && !peak.compare_exchange_weak(current, value)) {
  }
}

struct PrepareConcurrency
{
  std::atomic<int> active{0};
  std::atomic<int> peak{0};
  void enter()
  {
    const int now = active.fetch_add(1) + 1;
    update_peak(peak, now);
  }
  void leave() {active.fetch_sub(1);}
};

struct FakeModelState
{
  std::atomic<bool> block_prepare{false};
  std::atomic<bool> block_run{false};
  std::atomic<bool> release{false};
  std::atomic<bool> fail_prepare{false};
  std::atomic<bool> fail_run{false};
  std::atomic<int64_t> prepare_delay_ns{0};
  std::atomic<int64_t> run_delay_ns{0};
  std::atomic<int> prepare_calls{0};
  std::atomic<int> run_calls{0};
  std::mutex mutex;
  std::condition_variable cv;
  std::vector<uint64_t> ran_frames;
  void wait_if_blocked(bool block)
  {
    if (!block) {
      return;
    }
    std::unique_lock<std::mutex> lock(mutex);
    cv.wait(lock, [this]() {return release.load();});
  }
  void unblock()
  {
    release.store(true);
    {
      std::lock_guard<std::mutex> lock(mutex);
    }
    cv.notify_all();
  }
};

class FakeModelExecutor : public ModelExecutor
{
public:
  FakeModelExecutor(
    ModelKind kind, std::shared_ptr<FakeModelState> state,
    std::shared_ptr<PrepareConcurrency> concurrency)
  : kind_(kind), state_(std::move(state)), concurrency_(std::move(concurrency)) {}

  bool load(const ModelSpec &, std::string &) override {return true;}
  const char * backend() const override {return "fake";}
  std::unique_ptr<ModelExecutor> duplicate(
    int32_t, std::string &) const override
  {
    return std::make_unique<FakeModelExecutor>(kind_, state_, concurrency_);
  }

  bool prepareInput(const FrameView & view, std::string & error) override
  {
    state_->prepare_calls++;
    concurrency_->enter();
    struct Leave
    {
      PrepareConcurrency * value;
      ~Leave() {value->leave();}
    } leave{concurrency_.get()};
    if (view.data == nullptr || view.size == 0 ||
      view.width != TestFrameSource::kWidth || view.height != TestFrameSource::kHeight)
    {
      error = "fake executor received an invalid frame view";
      return false;
    }
    pending_frame_id_ = view.frame_id;
    state_->wait_if_blocked(state_->block_prepare.load());
    const int64_t delay = state_->prepare_delay_ns.load();
    if (delay > 0) {
      std::this_thread::sleep_for(std::chrono::nanoseconds(delay));
    }
    if (state_->fail_prepare.load()) {
      error = "fake prepare failure";
      return false;
    }
    return true;
  }

  bool run(RawModelOutput & out, std::string & error) override
  {
    state_->run_calls++;
    state_->wait_if_blocked(state_->block_run.load());
    const int64_t delay = state_->run_delay_ns.load();
    if (delay > 0) {
      std::this_thread::sleep_for(std::chrono::nanoseconds(delay));
    }
    if (state_->fail_run.load()) {
      error = "fake run failure";
      return false;
    }
    {
      std::lock_guard<std::mutex> lock(state_->mutex);
      state_->ran_frames.push_back(pending_frame_id_);
    }
    RawTensor tensor;
    tensor.name = kind_ == ModelKind::kSeg ? "detections" : "depth";
    tensor.dims = {1, 8};
    tensor.dtype = TensorDtype::kUint8;
    tensor.bytes.assign(8, 0);
    const uint64_t id = pending_frame_id_;
    std::memcpy(tensor.bytes.data(), &id, sizeof(id));
    out = RawModelOutput{};
    out.ok = true;
    out.tensors.push_back(std::move(tensor));
    return true;
  }

private:
  ModelKind kind_;
  std::shared_ptr<FakeModelState> state_;
  std::shared_ptr<PrepareConcurrency> concurrency_;
  uint64_t pending_frame_id_ = 0;
};

uint64_t tensor_frame_id(const RawModelOutput & output)
{
  if (!output.ok || output.tensors.empty() || output.tensors[0].bytes.size() < 8) {
    return 0;
  }
  uint64_t value = 0;
  std::memcpy(&value, output.tensors[0].bytes.data(), sizeof(value));
  return value;
}

struct StageFixture
{
  std::shared_ptr<FakeModelState> seg = std::make_shared<FakeModelState>();
  std::shared_ptr<FakeModelState> depth = std::make_shared<FakeModelState>();
  std::shared_ptr<PrepareConcurrency> concurrency =
    std::make_shared<PrepareConcurrency>();
  TestFrameSource source{8};
  PerceptionStageConfig config;
  std::unique_ptr<PerceptionStage> stage;
  std::mutex results_mutex;
  std::vector<PerceptionFrameResult> results;

  StageFixture()
  {
    config.enabled = true;
    config.seg_model_path = "fake-seg.rknn";
    config.depth_model_path = "fake-depth.rknn";
    config.adaptive_enabled = false;
    config.dup_context = true;
  }
  ~StageFixture()
  {
    if (stage) {
      stage->stop();
    }
  }

  bool start(std::string & error)
  {
    stage = std::make_unique<PerceptionStage>(config);
    stage->set_executor_factory(
      [this](const ModelSpec & spec, std::string & factory_error)
      -> std::unique_ptr<ModelExecutor> {
        (void)factory_error;
        return std::make_unique<FakeModelExecutor>(
          spec.kind, spec.kind == ModelKind::kSeg ? seg : depth, concurrency);
      });
    stage->set_result_sink(
      [this](PerceptionFrameResult && result, int64_t) {
        std::lock_guard<std::mutex> lock(results_mutex);
        results.push_back(std::move(result));
      });
    return stage->start(error);
  }

  size_t result_count()
  {
    std::lock_guard<std::mutex> lock(results_mutex);
    return results.size();
  }
  PerceptionFrameResult result(size_t index)
  {
    std::lock_guard<std::mutex> lock(results_mutex);
    return results.at(index);
  }
  FrameLease next_lease(int64_t capture_age_ns = 0)
  {
    const int64_t now = robot_webrtc::common::monotonic_now_ns();
    return source.acquire(now - capture_age_ns);
  }
};

uint64_t processed(const PerceptionStageStats & stats)
{
  return stats.frames_dispatched + stats.stride_skipped +
         stats.window_full_drops + stats.ring_full_drops + stats.stopped_drops;
}

void offer_one(StageFixture & fixture, int64_t capture_age_ns = 0)
{
  FrameLease lease = fixture.next_lease(capture_age_ns);
  ASSERT_TRUE(lease.valid());
  const uint64_t before = processed(fixture.stage->stats());
  const int64_t now = robot_webrtc::common::monotonic_now_ns();
  fixture.stage->offer(lease, now);
  const bool consumed = waitUntil(
    [&]() {return processed(fixture.stage->stats()) > before;}, 2000);
  ASSERT_TRUE(consumed) << "dispatcher did not consume the offered frame";
}

TEST(PerceptionStageConfig, RejectsNonAlignedInputsAndBadMasks)
{
  std::string error;
  PerceptionStageConfig config;
  config.enabled = true;
  config.seg_model_path = "seg.rknn";
  config.depth_model_path = "depth.rknn";
  EXPECT_TRUE(validate_perception_stage_config(config, error)) << error;
  config.seg_input_width = 640;
  config.seg_input_height = 360;
  EXPECT_FALSE(validate_perception_stage_config(config, error));
  EXPECT_NE(error.find("32"), std::string::npos);
  config = PerceptionStageConfig{};
  config.enabled = true;
  config.seg_model_path = "seg.rknn";
  config.depth_model_path = "depth.rknn";
  config.seg_cores = "9,9";
  EXPECT_FALSE(validate_perception_stage_config(config, error));
  config = PerceptionStageConfig{};
  config.enabled = true;
  config.seg_model_path = "seg.rknn";
  config.depth_model_path = "depth.rknn";
  config.seg_cores = "0,1,2";
  EXPECT_FALSE(validate_perception_stage_config(config, error));
  config.seg_cores = "0+1,2";
  EXPECT_TRUE(validate_perception_stage_config(config, error)) << error;
}

TEST(PerceptionStageConfig, ParsesPerWorkerCoreMasks)
{
  std::string error;
  const auto automatic = parse_core_mask_list("auto,auto", 2, error);
  ASSERT_EQ(automatic.size(), 2u);
  EXPECT_EQ(automatic[0], 0);
  EXPECT_EQ(automatic[1], 0);
  const auto single_cores = parse_core_mask_list("0,1", 2, error);
  ASSERT_EQ(single_cores.size(), 2u);
  EXPECT_EQ(single_cores[0], 1);
  EXPECT_EQ(single_cores[1], 2);
  const auto combined = parse_core_mask_list("0+1,2", 2, error);
  ASSERT_EQ(combined.size(), 2u);
  EXPECT_EQ(combined[0], 3);
  EXPECT_EQ(combined[1], 4);
  const auto all_cores = parse_core_mask_list("all", 3, error);
  ASSERT_EQ(all_cores.size(), 3u);
  EXPECT_EQ(all_cores[0], 7);
  EXPECT_EQ(all_cores[2], 7);
  EXPECT_TRUE(parse_core_mask_list("bogus", 1, error).empty());
  EXPECT_FALSE(error.empty());
  EXPECT_TRUE(parse_core_mask_list("0,1,2", 2, error).empty());
}

TEST(PerceptionStageConfig, InputTransformMatchesUltralyticsLetterbox)
{
  ModelSpec seg;
  seg.input_width = 640;
  seg.input_height = 640;
  seg.input_mode = InputMode::kLetterbox;
  const InputTransform wide = compute_input_transform(seg, 1536, 864);
  EXPECT_EQ(wide.resized_width, 640u);
  EXPECT_EQ(wide.resized_height, 360u);
  EXPECT_EQ(wide.pad_left, 0);
  EXPECT_EQ(wide.pad_top, 140);
  EXPECT_NEAR(wide.scale_x, 640.0 / 1536.0, 1e-9);
  EXPECT_NEAR(wide.scale_y, 360.0 / 864.0, 1e-9);
  const InputTransform tiny = compute_input_transform(seg, 64, 48);
  EXPECT_EQ(tiny.resized_width, 640u);
  EXPECT_EQ(tiny.resized_height, 480u);
  EXPECT_EQ(tiny.pad_top, 80);
  ModelSpec depth;
  depth.input_width = 768;
  depth.input_height = 768;
  depth.input_mode = InputMode::kStretch;
  const InputTransform stretch = compute_input_transform(depth, 1536, 864);
  EXPECT_EQ(stretch.resized_width, 768u);
  EXPECT_EQ(stretch.resized_height, 768u);
  EXPECT_EQ(stretch.pad_left, 0);
  EXPECT_EQ(stretch.pad_top, 0);
  EXPECT_DOUBLE_EQ(stretch.scale_x, 0.5);
  EXPECT_NEAR(stretch.scale_y, 768.0 / 864.0, 1e-9);
}

TEST(PerceptionStage, StartWithoutVendorBackendReportsUnavailable)
{
  PerceptionStageConfig config;
  config.enabled = true;
  config.seg_model_path = "missing-seg.rknn";
  config.depth_model_path = "missing-depth.rknn";
  PerceptionStage stage(config);
  std::string error;
  EXPECT_FALSE(stage.start(error));
  EXPECT_FALSE(error.empty());
  EXPECT_FALSE(stage.running());
  const PerceptionStageStatus status = stage.status(0);
  EXPECT_TRUE(status.enabled);
  EXPECT_FALSE(status.running);
  EXPECT_FALSE(status.available);
  EXPECT_FALSE(status.error.empty());
}

TEST(PerceptionStage, RunsSameFrameSegAndDepthAtTenHzStride)
{
  StageFixture fixture;
  std::string error;
  ASSERT_TRUE(fixture.start(error)) << error;
  ASSERT_TRUE(fixture.stage->running());
  for (int i = 0; i < 9; ++i) {
    offer_one(fixture, 30 * kMs);
  }
  ASSERT_TRUE(waitUntil([&]() {return fixture.result_count() == 3u;}, 4000));
  const PerceptionStageStats stats = fixture.stage->stats();
  EXPECT_EQ(stats.frames_offered, 9u);
  EXPECT_EQ(stats.frames_dispatched, 3u);
  EXPECT_EQ(stats.stride_skipped, 6u);
  EXPECT_EQ(stats.seg_completed, 3u);
  EXPECT_EQ(stats.depth_completed, 3u);
  EXPECT_EQ(stats.frames_published, 3u);
  EXPECT_EQ(stats.inbox_replaced, 0u);
  EXPECT_LE(stats.ring_peak_in_use, 4u);
  EXPECT_LE(stats.in_flight_peak, 4u);
  EXPECT_EQ(stats.active_stride, 3u);
  EXPECT_GT(stats.model_max_ms_p95, 0.0);
  EXPECT_GE(stats.system_ms_p50, 25.0);
  const PerceptionFrameResult first = fixture.result(0);
  const PerceptionFrameResult second = fixture.result(1);
  const PerceptionFrameResult third = fixture.result(2);
  EXPECT_EQ(first.frame_id, 1u);
  EXPECT_EQ(second.frame_id, 4u);
  EXPECT_EQ(third.frame_id, 7u);
  for (const auto & result : {first, second, third}) {
    EXPECT_TRUE(result.seg_ok);
    EXPECT_TRUE(result.depth_ok);
    EXPECT_TRUE(result.depth_valid);
    EXPECT_TRUE(result.depth_requested);
    EXPECT_EQ(tensor_frame_id(result.seg), result.frame_id);
    EXPECT_EQ(tensor_frame_id(result.depth), result.frame_id);
    EXPECT_GT(result.submit_ts_mono_ns, result.capture_ts_mono_ns);
    EXPECT_EQ(result.meta.ai_submit_ts_mono_ns, result.submit_ts_mono_ns);
    EXPECT_EQ(result.meta.ai_done_ts_mono_ns, result.join_done_ts_mono_ns);
    EXPECT_EQ(result.seg_transform.resized_width, 640u);
    EXPECT_EQ(result.seg_transform.resized_height, 480u);
    EXPECT_EQ(result.seg_transform.pad_top, 80);
    EXPECT_EQ(result.depth_transform.resized_width, 768u);
    EXPECT_EQ(result.depth_transform.resized_height, 768u);
  }
}

TEST(PerceptionStage, WindowFullDropsNewestWithoutBlocking)
{
  StageFixture fixture;
  fixture.config.in_flight_window = 1;
  fixture.config.ring_capacity = 1;
  fixture.seg->block_run = true;
  fixture.depth->block_run = true;
  std::string error;
  ASSERT_TRUE(fixture.start(error)) << error;
  offer_one(fixture);
  // Advance to the next stride-selected frame id (1 + 3).
  fixture.next_lease();
  fixture.next_lease();
  offer_one(fixture);
  ASSERT_TRUE(
    waitUntil(
      [&]() {
        const auto stats = fixture.stage->stats();
        return stats.window_full_drops == 1u;
      }, 3000));
  const PerceptionStageStats during = fixture.stage->stats();
  EXPECT_EQ(during.frames_dispatched, 1u);
  EXPECT_EQ(during.in_flight, 1u);
  EXPECT_EQ(fixture.result_count(), 0u);
  fixture.seg->unblock();
  fixture.depth->unblock();
  ASSERT_TRUE(waitUntil([&]() {return fixture.result_count() == 1u;}, 4000));
  EXPECT_EQ(fixture.result(0).frame_id, 1u);
  const PerceptionStageStats after = fixture.stage->stats();
  EXPECT_EQ(after.frames_published, 1u);
  EXPECT_EQ(after.in_flight, 0u);
}

TEST(PerceptionStage, DepthFailurePublishesSegOnly)
{
  StageFixture fixture;
  fixture.depth->fail_run = true;
  std::string error;
  ASSERT_TRUE(fixture.start(error)) << error;
  offer_one(fixture);
  ASSERT_TRUE(waitUntil([&]() {return fixture.result_count() == 1u;}, 4000));
  const PerceptionFrameResult result = fixture.result(0);
  EXPECT_TRUE(result.seg_ok);
  EXPECT_FALSE(result.depth_ok);
  EXPECT_FALSE(result.depth_valid);
  EXPECT_TRUE(result.depth_requested);
  EXPECT_EQ(result.depth_error, "fake run failure");
  EXPECT_TRUE(result.depth.tensors.empty());
  EXPECT_EQ(tensor_frame_id(result.seg), result.frame_id);
  const PerceptionStageStats stats = fixture.stage->stats();
  EXPECT_EQ(stats.seg_completed, 1u);
  EXPECT_EQ(stats.depth_failed, 1u);
  EXPECT_EQ(stats.depth_completed, 0u);
  EXPECT_EQ(stats.frames_published, 1u);
  EXPECT_GT(stats.worker_errors, 0u);
}

TEST(PerceptionStage, SegFailureStillJoinsDepthResult)
{
  StageFixture fixture;
  fixture.seg->fail_run = true;
  std::string error;
  ASSERT_TRUE(fixture.start(error)) << error;
  offer_one(fixture);
  ASSERT_TRUE(waitUntil([&]() {return fixture.result_count() == 1u;}, 4000));
  const PerceptionFrameResult result = fixture.result(0);
  EXPECT_FALSE(result.seg_ok);
  EXPECT_TRUE(result.depth_ok);
  EXPECT_TRUE(result.depth_valid);
  EXPECT_EQ(result.seg_error, "fake run failure");
  EXPECT_EQ(tensor_frame_id(result.depth), result.frame_id);
  const PerceptionStageStats stats = fixture.stage->stats();
  EXPECT_EQ(stats.seg_failed, 1u);
  EXPECT_EQ(stats.depth_completed, 1u);
  EXPECT_EQ(stats.frames_published, 1u);
}

TEST(PerceptionStage, JoinTimeoutPublishesPartialAndDropsLateResult)
{
  StageFixture fixture;
  fixture.config.join_timeout_ns = 50 * kMs;
  fixture.depth->block_run = true;
  std::string error;
  ASSERT_TRUE(fixture.start(error)) << error;
  offer_one(fixture);
  ASSERT_TRUE(waitUntil([&]() {return fixture.result_count() == 1u;}, 4000));
  const PerceptionFrameResult result = fixture.result(0);
  EXPECT_TRUE(result.seg_ok);
  EXPECT_FALSE(result.depth_ok);
  EXPECT_FALSE(result.depth_valid);
  EXPECT_TRUE(result.depth_requested);
  EXPECT_EQ(result.depth_error, "join timeout");
  auto stats = fixture.stage->stats();
  EXPECT_EQ(stats.join_timeouts, 1u);
  EXPECT_EQ(stats.depth_timeouts, 1u);
  EXPECT_EQ(stats.depth_completed, 0u);
  EXPECT_EQ(stats.frames_published, 1u);
  fixture.depth->unblock();
  ASSERT_TRUE(waitUntil([&]() {return fixture.stage->stats().late_results >= 1u;}, 4000));
  stats = fixture.stage->stats();
  EXPECT_EQ(stats.depth_completed, 0u);
  EXPECT_EQ(stats.depth_failed, 0u);
  EXPECT_EQ(stats.worker_errors, 0u);
}

TEST(PerceptionStage, StaleResultIsDroppedByTtl)
{
  StageFixture fixture;
  fixture.config.result_ttl_ns = 50 * kMs;
  std::string error;
  ASSERT_TRUE(fixture.start(error)) << error;
  // This frame is already older than its TTL when it reaches the dispatcher.
  offer_one(fixture, 100 * kMs);
  ASSERT_TRUE(
    waitUntil(
      [&]() {
        return fixture.stage->stats().stale_results >= 1u;
      }, 4000));
  const PerceptionStageStats stats = fixture.stage->stats();
  EXPECT_EQ(stats.frames_joined, 1u);
  EXPECT_EQ(stats.frames_published, 0u);
  EXPECT_EQ(fixture.result_count(), 0u);
}

TEST(PerceptionStage, JoinTimeoutIsCappedByTtlSoSegOnlyStillPublishes)
{
  StageFixture fixture;
  // Default join_timeout (1 s) is longer than the TTL: the partial result must
  // still be published before the TTL expires instead of arriving stale.
  fixture.config.result_ttl_ns = 120 * kMs;
  fixture.depth->block_run = true;
  std::string error;
  ASSERT_TRUE(fixture.start(error)) << error;
  offer_one(fixture);
  ASSERT_TRUE(waitUntil([&]() {return fixture.result_count() == 1u;}, 4000));
  const PerceptionFrameResult result = fixture.result(0);
  EXPECT_TRUE(result.seg_ok);
  EXPECT_FALSE(result.depth_ok);
  EXPECT_FALSE(result.depth_valid);
  EXPECT_TRUE(result.depth_requested);
  EXPECT_EQ(result.depth_error, "join timeout");
  const PerceptionStageStats stats = fixture.stage->stats();
  EXPECT_EQ(stats.frames_published, 1u);
  EXPECT_EQ(stats.stale_results, 0u);
  EXPECT_EQ(stats.join_timeouts, 1u);
  fixture.depth->unblock();
  ASSERT_TRUE(
    waitUntil(
      [&]() {
        return fixture.stage->stats().late_results >= 1u;
      }, 4000));
}

TEST(PerceptionStage, RgaConcurrencyIsBounded)
{
  {
    StageFixture fixture;
    fixture.config.max_rga_concurrency = 1;
    fixture.config.adaptive_enabled = false;
    fixture.seg->prepare_delay_ns = 5 * kMs;
    fixture.depth->prepare_delay_ns = 5 * kMs;
    std::string error;
    ASSERT_TRUE(fixture.start(error)) << error;
    for (int i = 0; i < 9; ++i) {
      offer_one(fixture);
    }
    ASSERT_TRUE(waitUntil([&]() {return fixture.result_count() == 3u;}, 5000));
    EXPECT_EQ(fixture.concurrency->peak.load(), 1);
    const auto stats = fixture.stage->stats();
    EXPECT_EQ(stats.seg_completed, 3u);
    EXPECT_EQ(stats.depth_completed, 3u);
  }
  {
    StageFixture fixture;
    fixture.config.max_rga_concurrency = 2;
    fixture.config.adaptive_enabled = false;
    fixture.seg->prepare_delay_ns = 2 * kMs;
    fixture.depth->prepare_delay_ns = 2 * kMs;
    std::string error;
    ASSERT_TRUE(fixture.start(error)) << error;
    for (int i = 0; i < 9; ++i) {
      offer_one(fixture);
    }
    ASSERT_TRUE(waitUntil([&]() {return fixture.result_count() == 3u;}, 5000));
    EXPECT_LE(fixture.concurrency->peak.load(), 2);
  }
}

TEST(PerceptionStage, DegradeLadderEscalatesAndRecovers)
{
  StageFixture fixture;
  fixture.config.adaptive_enabled = true;
  fixture.config.in_flight_window = 1;
  fixture.config.ring_capacity = 1;
  fixture.config.ladder.sustained_pressure_ns = 100 * kMs;
  fixture.config.ladder.recovery_stable_ns = 100 * kMs;
  // The escalation deliberately outlives the default 300 ms result TTL.
  fixture.config.join_timeout_ns = 5'000 * kMs;
  fixture.config.result_ttl_ns = 5'000 * kMs;
  fixture.depth->block_run = true;
  std::string error;
  ASSERT_TRUE(fixture.start(error)) << error;
  offer_one(fixture);
  const auto deadline = std::chrono::steady_clock::now() +
    std::chrono::seconds(4);
  while (std::chrono::steady_clock::now() < deadline) {
    const auto stats = fixture.stage->stats();
    if (stats.degrade_level >= 3u && stats.stopped_drops >= 1u) {
      break;
    }
    offer_one(fixture);
    std::this_thread::sleep_for(std::chrono::milliseconds(30));
  }
  auto stats = fixture.stage->stats();
  ASSERT_EQ(stats.degrade_level, 3u);
  EXPECT_GE(stats.degrade_escalations, 2u);
  EXPECT_GE(stats.stopped_drops, 1u);
  fixture.depth->unblock();
  ASSERT_TRUE(
    waitUntil(
      [&]() {
        const auto s = fixture.stage->stats();
        return s.frames_joined >= 1u && s.in_flight == 0u;
      }, 4000));
  ASSERT_TRUE(
    waitUntil(
      [&]() {
        const auto s = fixture.stage->stats();
        return s.degrade_level == 0u && s.degrade_recoveries >= 3u;
      }, 5000));
  stats = fixture.stage->stats();
  EXPECT_EQ(stats.active_stride, 3u);
  EXPECT_EQ(stats.frames_published, 1u);
}

TEST(PerceptionStage, StopAndRestartRebuildsWorkers)
{
  StageFixture fixture;
  std::string error;
  ASSERT_TRUE(fixture.start(error)) << error;
  offer_one(fixture);
  ASSERT_TRUE(waitUntil([&]() {return fixture.result_count() == 1u;}, 4000));
  fixture.stage->stop();
  EXPECT_FALSE(fixture.stage->running());
  const auto stopped = fixture.stage->status(0);
  EXPECT_FALSE(stopped.available);
  EXPECT_EQ(stopped.stats.frames_published, 1u);
  ASSERT_TRUE(fixture.stage->start(error)) << error;
  EXPECT_TRUE(fixture.stage->running());
  // After a restart the first offered frame is dispatched again.
  offer_one(fixture);
  ASSERT_TRUE(waitUntil([&]() {return fixture.result_count() == 2u;}, 4000));
  EXPECT_EQ(fixture.result(1).frame_id, 2u);
}

TEST(PerceptionStage, SlowWorkersDoNotHoldPoolLeases)
{
  StageFixture fixture;
  fixture.config.in_flight_window = 1;
  fixture.config.ring_capacity = 1;
  fixture.seg->block_run = true;
  fixture.depth->block_run = true;
  std::string error;
  ASSERT_TRUE(fixture.start(error)) << error;
  offer_one(fixture);
  // The dispatcher copied the frame into the AI-owned ring and released the
  // media pool lease even though both model workers are still blocked.
  ASSERT_TRUE(
    waitUntil(
      [&]() {
        return fixture.source.pool().stats().slots_leased == 0u;
      }, 2000));
  PerceptionStageStats ring_stats = fixture.stage->stats();
  EXPECT_EQ(ring_stats.in_flight, 1u);
  EXPECT_EQ(ring_stats.ring_in_use, 1u);
  // Later offers hit the in-flight window cap and release their leases too.
  fixture.next_lease();
  fixture.next_lease();
  offer_one(fixture);
  ASSERT_TRUE(
    waitUntil(
      [&]() {
        return fixture.source.pool().stats().slots_leased == 0u;
      }, 2000));
  EXPECT_EQ(fixture.stage->stats().window_full_drops, 1u);
  fixture.seg->unblock();
  fixture.depth->unblock();
  ASSERT_TRUE(waitUntil([&]() {return fixture.result_count() == 1u;}, 4000));
  EXPECT_EQ(fixture.result(0).frame_id, 1u);
  ring_stats = fixture.stage->stats();
  EXPECT_EQ(ring_stats.ring_in_use, 0u);
}

TEST(PerceptionStageDiagnostics, FormatsKeysAndFallbackError)
{
  PerceptionStageStatus status;
  status.enabled = true;
  status.running = true;
  status.available = true;
  status.seg_backend = "rknn";
  status.depth_backend = "rknn";
  status.stats.system_ms_p95 = 42.5;
  status.stats.degrade_level = 1;
  status.stats.frames_published = 7;
  const auto fields = perception_diagnostics_fields(status, "fallback");
  std::vector<std::pair<std::string, std::string>> pairs;
  for (const auto & field : fields) {
    pairs.emplace_back(field.key, field.value);
  }
  auto has = [&pairs](const std::string & key, const std::string & value) {
      for (const auto & item : pairs) {
        if (item.first == key && item.second == value) {
          return true;
        }
      }
      return false;
    };
  EXPECT_TRUE(has("perception.available", "true"));
  EXPECT_TRUE(has("perception.error", "fallback"));
  EXPECT_TRUE(has("perception.system_ms_p95", "42.500"));
  EXPECT_TRUE(has("perception.degrade.name", "low_fps"));
  EXPECT_TRUE(has("perception.frames_published", "7"));
  EXPECT_TRUE(has("perception.seg.backend", "rknn"));
}
}  // namespace
