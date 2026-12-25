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
#include <memory>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "encode_test_support.hpp"
#include "robot_webrtc/av/encode/encode_diagnostics.hpp"
#include "robot_webrtc/av/encode/encode_stage.hpp"
#include "robot_webrtc/av/encode/video_scaler.hpp"

namespace
{
using robot_webrtc::av::EncodeOutput;
using robot_webrtc::av::EncodeOutputStatus;
using robot_webrtc::av::EncodeStage;
using robot_webrtc::av::EncodeStageConfig;
using robot_webrtc::av::EncodeStageStats;
using robot_webrtc::av::FrameLease;
using robot_webrtc::av::VideoAccessUnitPtr;
using robot_webrtc::av::VideoEncoderConfig;
using robot_webrtc::av::test::FakeVideoEncoder;
using robot_webrtc::av::test::TestFrameSource;
using robot_webrtc::av::test::waitUntil;

class FakeClock
{
public:
  int64_t tick() {return now_.fetch_add(1'000'000);}
  int64_t stamp() const {return now_.load();}

private:
  std::atomic<int64_t> now_{1'000'000'000};
};

EncodeOutputStatus findOutput(const EncodeStageStats & stats, const std::string & name)
{
  for (const auto & output : stats.outputs) {
    if (output.name == name) {
      return output;
    }
  }
  return EncodeOutputStatus{};
}

EncodeStageConfig baseConfig()
{
  EncodeStageConfig config;
  config.enabled = true;
  config.encoder.fps = 30;
  config.encoder.gop_frames = 1000;
  config.encoder.bitrate_bps = 4'000'000;
  config.max_pending_frames = 2;
  config.max_queue_bytes = 1 << 20;
  return config;
}

struct StageFixture
{
  FakeClock clock;
  TestFrameSource source{16};
  std::unique_ptr<FakeVideoEncoder> fake_owner = std::make_unique<FakeVideoEncoder>();
  FakeVideoEncoder * fake = fake_owner.get();
  std::unique_ptr<EncodeStage> stage;

  bool start(const EncodeStageConfig & config)
  {
    stage = std::make_unique<EncodeStage>(
      config, std::move(fake_owner),
      [this]() {return clock.tick();});
    std::string error;
    return stage->start(error);
  }
};

TEST(EncodeStage, EncodesAccessUnitAndReleasesLeaseAfterCompletion)
{
  StageFixture fixture;
  EncodeStageConfig config = baseConfig();
  config.max_pending_frames = 2;
  ASSERT_TRUE(fixture.start(config))
    << "stage should start with the fake encoder";
  EncodeOutput output = fixture.stage->addOutput("viewer");

  FrameLease lease = fixture.source.acquire(fixture.clock.stamp());
  const uint64_t frame_id = lease.meta().frame_id;
  const int64_t capture_ts = lease.meta().capture_ts_mono_ns;
  fixture.stage->offer(lease, fixture.clock.tick());
  lease = FrameLease();

  ASSERT_TRUE(
    waitUntil([&]() {return fixture.stage->stats().frames_encoded >= 1;}));
  const EncodeStageStats stats = fixture.stage->stats();
  EXPECT_EQ(stats.frames_offered, 1u);
  EXPECT_EQ(stats.frames_submitted, 1u);
  EXPECT_EQ(stats.frames_encoded, 1u);
  EXPECT_EQ(stats.encoder_in_flight, 0u);
  EXPECT_EQ(stats.input_queue_depth, 0u);
  EXPECT_GE(stats.latency_ms_last, 0.0);
  EXPECT_EQ(stats.outputs.size(), 1u);
  EXPECT_EQ(fixture.source.pool().stats().slots_leased, 0u);
  EXPECT_EQ(
    fixture.source.pool().stats().leases_released,
    fixture.source.pool().stats().leases_created);

  VideoAccessUnitPtr unit = output.queue->pop();
  ASSERT_TRUE(unit);
  EXPECT_EQ(unit->frame_id, frame_id);
  EXPECT_EQ(unit->capture_ts_mono_ns, capture_ts);
  EXPECT_TRUE(unit->keyframe);
  EXPECT_EQ(unit->width, TestFrameSource::kWidth);
  EXPECT_EQ(unit->height, TestFrameSource::kHeight);
  EXPECT_FALSE(unit->data.empty());

  const auto status = fixture.stage->status();
  EXPECT_TRUE(status.available);
  EXPECT_EQ(status.encoder_name, "fake");
  fixture.stage->stop();
  EXPECT_FALSE(fixture.fake->is_open());
}

TEST(EncodeStage, NewOutputStartsAtKeyframeAndSkipsEarlierNonKey)
{
  StageFixture fixture;
  EncodeStageConfig config = baseConfig();
  config.encoder.gop_frames = 1000;
  ASSERT_TRUE(fixture.start(config));
  EncodeOutput existing = fixture.stage->addOutput("existing");

  FrameLease frame0 = fixture.source.acquire(fixture.clock.stamp());
  fixture.stage->offer(frame0, fixture.clock.tick());
  frame0 = FrameLease();
  ASSERT_TRUE(
    waitUntil([&]() {return fixture.stage->stats().frames_encoded >= 1;}));
  auto first = existing.queue->pop();
  ASSERT_TRUE(first);
  EXPECT_TRUE(first->keyframe);

  fixture.fake->setHoldOutputs(true);
  FrameLease frame1 = fixture.source.acquire(fixture.clock.stamp());
  const uint64_t frame1_id = frame1.meta().frame_id;
  fixture.stage->offer(frame1, fixture.clock.tick());
  frame1 = FrameLease();
  ASSERT_TRUE(
    waitUntil([&]() {return fixture.fake->stats().in_flight >= 1;}));

  // The in-flight frame is a non-keyframe.  A viewer that joins now must not
  // receive it before the requested IDR.
  EncodeOutput late = fixture.stage->addOutput("late");
  fixture.fake->setHoldOutputs(false);
  ASSERT_TRUE(
    waitUntil([&]() {return fixture.stage->stats().frames_encoded >= 2;}));
  const auto after_second = fixture.stage->stats();
  const auto late_after_second = findOutput(after_second, "late");
  EXPECT_GE(late_after_second.skipped_before_keyframe, 1u);
  EXPECT_EQ(late_after_second.queue.pushed, 0u);
  auto skipped = late.queue->pop();
  EXPECT_FALSE(skipped);

  FrameLease frame2 = fixture.source.acquire(fixture.clock.stamp());
  const uint64_t frame2_id = frame2.meta().frame_id;
  fixture.stage->offer(frame2, fixture.clock.tick());
  frame2 = FrameLease();
  ASSERT_TRUE(
    waitUntil([&]() {return fixture.stage->stats().frames_encoded >= 3;}));

  auto late_first = late.queue->pop();
  ASSERT_TRUE(late_first);
  EXPECT_EQ(late_first->frame_id, frame2_id);
  EXPECT_TRUE(late_first->keyframe);
  EXPECT_NE(frame1_id, late_first->frame_id);
  fixture.stage->stop();
}

TEST(EncodeStage, RequestKeyframeMakesNextAccessUnitIdr)
{
  StageFixture fixture;
  EncodeStageConfig config = baseConfig();
  ASSERT_TRUE(fixture.start(config));
  EncodeOutput output = fixture.stage->addOutput("viewer");

  FrameLease frame0 = fixture.source.acquire(fixture.clock.stamp());
  fixture.stage->offer(frame0, fixture.clock.tick());
  frame0 = FrameLease();
  ASSERT_TRUE(
    waitUntil([&]() {return fixture.stage->stats().frames_encoded >= 1;}));
  FrameLease frame1 = fixture.source.acquire(fixture.clock.stamp());
  fixture.stage->offer(frame1, fixture.clock.tick());
  frame1 = FrameLease();
  ASSERT_TRUE(
    waitUntil([&]() {return fixture.stage->stats().frames_encoded >= 2;}));

  fixture.stage->requestKeyframe();
  FrameLease frame2 = fixture.source.acquire(fixture.clock.stamp());
  const uint64_t frame2_id = frame2.meta().frame_id;
  fixture.stage->offer(frame2, fixture.clock.tick());
  frame2 = FrameLease();
  ASSERT_TRUE(
    waitUntil([&]() {return fixture.stage->stats().frames_encoded >= 3;}));

  VideoAccessUnitPtr first = output.queue->pop();
  ASSERT_TRUE(first);
  EXPECT_TRUE(first->keyframe);
  VideoAccessUnitPtr second = output.queue->pop();
  ASSERT_TRUE(second);
  EXPECT_FALSE(second->keyframe);
  VideoAccessUnitPtr third = output.queue->pop();
  ASSERT_TRUE(third);
  EXPECT_TRUE(third->keyframe);
  EXPECT_EQ(third->frame_id, frame2_id);
  EXPECT_GE(fixture.stage->stats().keyframe_requests, 1u);
  fixture.stage->stop();
}

TEST(EncodeStage, OutputQueueOverflowDropsOldestNonKeyAndRequestsIdr)
{
  StageFixture fixture;
  EncodeStageConfig config = baseConfig();
  config.encoder.gop_frames = 1000;
  config.max_pending_frames = 8;
  fixture.fake->setFrameSizes(2000, 1000);
  ASSERT_TRUE(fixture.start(config));
  EncodeOutput output = fixture.stage->addOutput("viewer", 3500);

  std::vector<uint64_t> frame_ids;
  for (int i = 0; i < 3; ++i) {
    FrameLease lease = fixture.source.acquire(fixture.clock.stamp());
    frame_ids.push_back(lease.meta().frame_id);
    fixture.stage->offer(lease, fixture.clock.tick());
  }
  ASSERT_TRUE(
    waitUntil([&]() {return fixture.stage->stats().frames_encoded >= 3;}));
  EncodeStageStats after_three = fixture.stage->stats();
  const auto viewer = findOutput(after_three, "viewer");
  EXPECT_EQ(viewer.queue.dropped_non_keyframes, 1u);
  EXPECT_EQ(viewer.queue.queued_frames, 2u);
  EXPECT_EQ(viewer.queue.queued_bytes, 3000u);
  EXPECT_GE(viewer.queue.keyframe_requests, 1u);
  EXPECT_GE(after_three.keyframe_requests, 1u);

  FrameLease last_frame = fixture.source.acquire(fixture.clock.stamp());
  const uint64_t last_id = last_frame.meta().frame_id;
  fixture.stage->offer(last_frame, fixture.clock.tick());
  ASSERT_TRUE(
    waitUntil([&]() {return fixture.stage->stats().frames_encoded >= 4;}));

  EncodeStageStats after_four = fixture.stage->stats();
  const auto viewer_final = findOutput(after_four, "viewer");
  EXPECT_EQ(viewer_final.queue.dropped_non_keyframes, 2u);
  EXPECT_EQ(viewer_final.queue.dropped_keyframes, 1u);
  EXPECT_EQ(viewer_final.queue.queued_frames, 1u);
  EXPECT_TRUE(after_four.last_keyframe);
  VideoAccessUnitPtr only = output.queue->pop();
  ASSERT_TRUE(only);
  EXPECT_EQ(only->frame_id, last_id);
  EXPECT_TRUE(only->keyframe);
  EXPECT_FALSE(output.queue->pop());
  fixture.stage->stop();
}

TEST(EncodeStage, OfferDoesNotBlockAndDropsOldestPendingInput)
{
  StageFixture fixture;
  EncodeStageConfig config = baseConfig();
  config.max_pending_frames = 1;
  ASSERT_TRUE(fixture.start(config));
  EncodeOutput output = fixture.stage->addOutput("viewer");

  fixture.fake->setBlockPut(true);
  FrameLease frame0 = fixture.source.acquire(fixture.clock.stamp());
  const uint64_t frame0_id = frame0.meta().frame_id;
  fixture.stage->offer(frame0, fixture.clock.tick());
  frame0 = FrameLease();
  ASSERT_TRUE(waitUntil([&]() {return fixture.fake->putEntered() >= 1;}));

  FrameLease frame1 = fixture.source.acquire(fixture.clock.stamp());
  fixture.stage->offer(frame1, fixture.clock.tick());
  frame1 = FrameLease();
  FrameLease frame2 = fixture.source.acquire(fixture.clock.stamp());
  const uint64_t frame2_id = frame2.meta().frame_id;
  const auto offer_start = std::chrono::steady_clock::now();
  fixture.stage->offer(frame2, fixture.clock.tick());
  const auto offer_elapsed = std::chrono::steady_clock::now() - offer_start;
  frame2 = FrameLease();
  EXPECT_LT(
    std::chrono::duration_cast<std::chrono::milliseconds>(offer_elapsed).count(),
    50);

  ASSERT_TRUE(
    waitUntil([&]() {return fixture.stage->stats().frames_dropped_input >= 1;}));
  EncodeStageStats blocked = fixture.stage->stats();
  EXPECT_EQ(blocked.frames_offered, 3u);
  EXPECT_EQ(blocked.frames_dropped_input, 1u);
  EXPECT_EQ(blocked.frames_submitted, 0u);
  EXPECT_EQ(blocked.input_queue_depth, 1u);
  EXPECT_EQ(fixture.source.pool().stats().slots_leased, 2u);

  fixture.fake->setBlockPut(false);
  ASSERT_TRUE(
    waitUntil([&]() {return fixture.stage->stats().frames_encoded >= 2;}));
  ASSERT_TRUE(
    waitUntil(
      [&]() {
        return fixture.source.pool().stats().slots_leased == 0u;
      }));
  EncodeStageStats final_stats = fixture.stage->stats();
  EXPECT_EQ(final_stats.frames_encoded, 2u);
  EXPECT_EQ(final_stats.frames_dropped_input, 1u);
  EXPECT_GE(final_stats.keyframe_requests, 1u);
  EXPECT_EQ(
    fixture.source.pool().stats().leases_released,
    fixture.source.pool().stats().leases_created);

  VideoAccessUnitPtr first = output.queue->pop();
  ASSERT_TRUE(first);
  EXPECT_EQ(first->frame_id, frame0_id);
  VideoAccessUnitPtr second = output.queue->pop();
  ASSERT_TRUE(second);
  EXPECT_EQ(second->frame_id, frame2_id);
  EXPECT_TRUE(second->keyframe);
  fixture.stage->stop();
}

TEST(EncodeStage, ReconfigureAppliesBetweenFramesAndRequestsIdr)
{
  StageFixture fixture;
  EncodeStageConfig config = baseConfig();
  ASSERT_TRUE(fixture.start(config));
  EncodeOutput output = fixture.stage->addOutput("viewer");

  FrameLease frame0 = fixture.source.acquire(fixture.clock.stamp());
  fixture.stage->offer(frame0, fixture.clock.tick());
  frame0 = FrameLease();
  ASSERT_TRUE(
    waitUntil([&]() {return fixture.stage->stats().frames_encoded >= 1;}));
  FrameLease frame1 = fixture.source.acquire(fixture.clock.stamp());
  fixture.stage->offer(frame1, fixture.clock.tick());
  frame1 = FrameLease();
  ASSERT_TRUE(
    waitUntil([&]() {return fixture.stage->stats().frames_encoded >= 2;}));

  VideoEncoderConfig next = config.encoder;
  next.fps = 15;
  next.bitrate_bps = 2'800'000;
  next.gop_frames = 21;
  fixture.stage->requestReconfigure(next);
  FrameLease frame2 = fixture.source.acquire(fixture.clock.stamp());
  fixture.stage->offer(frame2, fixture.clock.tick());
  frame2 = FrameLease();
  ASSERT_TRUE(
    waitUntil([&]() {return fixture.stage->stats().frames_encoded >= 3;}));

  EXPECT_EQ(fixture.fake->reconfigures(), 1);
  EXPECT_EQ(fixture.fake->config().fps, 15);
  EXPECT_EQ(fixture.fake->config().bitrate_bps, 2'800'000);
  EXPECT_EQ(fixture.fake->config().gop_frames, 21);
  EXPECT_EQ(fixture.stage->stats().reconfigures, 1u);
  EXPECT_TRUE(fixture.stage->stats().last_keyframe);
  VideoAccessUnitPtr unit = output.queue->pop();
  ASSERT_TRUE(unit);
  EXPECT_TRUE(unit->keyframe);
  fixture.stage->stop();
}

TEST(EncodeStage, RejectedOversizedKeyframeKeepsNewOutputWaiting)
{
  StageFixture fixture;
  EncodeStageConfig config = baseConfig();
  config.encoder.gop_frames = 1000;
  config.max_pending_frames = 8;
  fixture.fake->setFrameSizes(2000, 1000);
  ASSERT_TRUE(fixture.start(config));
  EncodeOutput tiny = fixture.stage->addOutput("tiny", 1000);

  FrameLease frame0 = fixture.source.acquire(fixture.clock.stamp());
  fixture.stage->offer(frame0, fixture.clock.tick());
  frame0 = FrameLease();
  ASSERT_TRUE(
    waitUntil([&]() {return fixture.stage->stats().frames_encoded >= 1;}));
  const auto after_rejected = fixture.stage->stats();
  const auto tiny_status = findOutput(after_rejected, "tiny");
  EXPECT_EQ(tiny_status.queue.pushed, 0u);
  EXPECT_EQ(tiny_status.queue.dropped_incoming, 1u);
  EXPECT_EQ(tiny.queue->sizeFrames(), 0u);

  // The rejected keyframe must not unlock the output: a following frame is
  // only accepted once a new keyframe fits the budget.
  fixture.fake->setFrameSizes(800, 400);
  FrameLease frame1 = fixture.source.acquire(fixture.clock.stamp());
  const uint64_t frame1_id = frame1.meta().frame_id;
  fixture.stage->offer(frame1, fixture.clock.tick());
  frame1 = FrameLease();
  ASSERT_TRUE(
    waitUntil([&]() {return fixture.stage->stats().frames_encoded >= 2;}));
  ASSERT_TRUE(waitUntil([&]() {return tiny.queue->sizeFrames() >= 1;}));
  auto first = tiny.queue->pop();
  ASSERT_TRUE(first);
  EXPECT_EQ(first->frame_id, frame1_id);
  EXPECT_TRUE(first->keyframe);
  fixture.stage->stop();
}

TEST(EncodeStage, DiagnosticsExposeEncodeAndQueueState)
{
  StageFixture fixture;
  EncodeStageConfig config = baseConfig();
  ASSERT_TRUE(fixture.start(config));
  EncodeOutput output = fixture.stage->addOutput("viewer");
  FrameLease lease = fixture.source.acquire(fixture.clock.stamp());
  fixture.stage->offer(lease, fixture.clock.tick());
  lease = FrameLease();
  ASSERT_TRUE(
    waitUntil([&]() {return fixture.stage->stats().frames_encoded >= 1;}));
  ASSERT_TRUE(waitUntil([&]() {return output.queue->sizeFrames() >= 1;}));

  const auto fields = robot_webrtc::av::encode_diagnostics_fields(
    fixture.stage->status(), "fallback");
  auto value_of = [&fields](const std::string & key) {
      for (const auto & field : fields) {
        if (field.key == key) {
          return field.value;
        }
      }
      return std::string("missing");
    };
  EXPECT_EQ(value_of("encode.enabled"), "true");
  EXPECT_EQ(value_of("encode.available"), "true");
  EXPECT_EQ(value_of("encode.encoder"), "fake");
  EXPECT_NE(value_of("encode.latency_ms_p95"), "missing");
  EXPECT_EQ(value_of("encode.output.viewer.depth_frames"), "1");
  EXPECT_EQ(value_of("encode.output.viewer.pushed"), "1");
  EXPECT_EQ(value_of("encode.output.viewer.popped"), "0");
  EXPECT_EQ(value_of("encode.input_queue_depth"), "0");
  EXPECT_EQ(value_of("encode.error"), "fallback");
  EXPECT_FALSE(output.queue->pop() == nullptr);
  fixture.stage->stop();
}

TEST(EncodeStage, TenMinuteSoakNoLeaseOrQueueLeak)
{
  StageFixture fixture;
  EncodeStageConfig config = baseConfig();
  config.max_pending_frames = 2;
  config.max_queue_bytes = 1 << 20;
  ASSERT_TRUE(fixture.start(config));
  EncodeOutput output = fixture.stage->addOutput("sink");

  const uint64_t total_frames = 18'000;  // 30 fps for 10 minutes
  uint64_t offered = 0;
  uint64_t popped = 0;
  while (offered < total_frames) {
    const EncodeStageStats current = fixture.stage->stats();
    const bool can_feed =
      current.input_queue_depth < 2 &&
      current.pending_submit_depth < 2 &&
      fixture.source.pool().stats().slots_free > 4;
    if (can_feed) {
      FrameLease lease = fixture.source.acquire(fixture.clock.stamp());
      ASSERT_TRUE(lease.valid());
      fixture.stage->offer(lease, fixture.clock.tick());
      offered++;
    }
    for (;; ) {
      VideoAccessUnitPtr unit = output.queue->pop();
      if (!unit) {
        break;
      }
      popped++;
    }
    if (!can_feed) {
      std::this_thread::sleep_for(std::chrono::microseconds(50));
    }
  }
  ASSERT_TRUE(
    waitUntil(
      [&]() {
        const EncodeStageStats current = fixture.stage->stats();
        return current.frames_encoded + current.frames_dropped_input >= total_frames;
      },
      30'000));
  for (;; ) {
    VideoAccessUnitPtr unit = output.queue->pop();
    if (!unit) {
      break;
    }
    popped++;
  }
  ASSERT_TRUE(
    waitUntil(
      [&]() {
        return fixture.source.pool().stats().slots_leased == 0u;
      }));

  const EncodeStageStats final_stats = fixture.stage->stats();
  EXPECT_EQ(final_stats.frames_dropped_input, 0u);
  EXPECT_EQ(final_stats.frames_encoded, total_frames);
  EXPECT_EQ(popped, total_frames);
  EXPECT_EQ(final_stats.input_queue_depth, 0u);
  EXPECT_EQ(final_stats.pending_submit_depth, 0u);
  EXPECT_EQ(final_stats.encoder_in_flight, 0u);
  const auto sink = findOutput(final_stats, "sink");
  EXPECT_EQ(sink.queue.queued_frames, 0u);
  EXPECT_LE(sink.queue.max_depth_frames, 8u);
  EXPECT_EQ(
    fixture.source.pool().stats().leases_released,
    fixture.source.pool().stats().leases_created);
  fixture.stage->stop();
  EXPECT_EQ(fixture.stage->stats().frames_dropped_on_stop, 0u);
}

TEST(EncodeStage, ScalesFramesWhenReconfiguredToTargetGeometry)
{
  FakeClock clock;
  TestFrameSource source{16};
  auto fake_owner = std::make_unique<FakeVideoEncoder>();
  FakeVideoEncoder * fake = fake_owner.get();
  EncodeStageConfig config = baseConfig();
  robot_webrtc::av::VideoScalerConfig scaler_config;
  scaler_config.prefer_hardware = false;
  scaler_config.now_fn = [&clock]() {return clock.tick();};
  std::string error;
  auto scaler =
    robot_webrtc::av::make_nv12_video_scaler(scaler_config, error);
  ASSERT_TRUE(scaler) << error;
  EncodeStage stage(
    config, std::move(fake_owner),
    [&clock]() {return clock.tick();}, std::move(scaler));
  ASSERT_TRUE(stage.start(error)) << error;
  EncodeOutput output = stage.addOutput("viewer");

  FrameLease frame0 = source.acquire(clock.stamp());
  stage.offer(frame0, clock.tick());
  frame0 = FrameLease();
  VideoAccessUnitPtr first;
  ASSERT_TRUE(
    waitUntil(
      [&]() {
        if (!first) {
          first = output.queue->pop();
        }
        return first != nullptr;
      }));
  EXPECT_EQ(first->width, TestFrameSource::kWidth);
  EXPECT_EQ(first->height, TestFrameSource::kHeight);

  VideoEncoderConfig next = config.encoder;
  next.width = 32;
  next.height = 24;
  next.fps = 15;
  next.bitrate_bps = 1'000'000;
  stage.requestReconfigure(next);
  FrameLease frame1 = source.acquire(clock.stamp());
  stage.offer(frame1, clock.tick());
  frame1 = FrameLease();
  VideoAccessUnitPtr second;
  ASSERT_TRUE(
    waitUntil(
      [&]() {
        if (!second) {
          second = output.queue->pop();
        }
        return second != nullptr;
      }));
  EXPECT_EQ(second->width, 32u);
  EXPECT_EQ(second->height, 24u);
  EXPECT_EQ(second->meta.width, 32u);
  EXPECT_EQ(second->meta.height, 24u);
  EXPECT_EQ(fake->config().width, 32);
  EXPECT_EQ(fake->config().height, 24);
  EXPECT_EQ(stage.stats().scale_failures, 0u);
  EXPECT_GT(second->meta.encode_submit_ts_mono_ns, 0);
  EXPECT_GT(second->meta.encode_done_ts_mono_ns, 0);
  EXPECT_GE(
    second->meta.encode_done_ts_mono_ns,
    second->meta.encode_submit_ts_mono_ns);
  stage.stop();
}
}  // namespace
