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

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <deque>
#include <memory>
#include <string>
#include <tuple>
#include <vector>

#include "robot_webrtc/av/perception/av_perception_codec.hpp"
#include "robot_webrtc/av/perception/byte_track.hpp"
#include "robot_webrtc/av/perception/perception_compensation.hpp"
#include "robot_webrtc/av/perception/perception_postprocess.hpp"
#include "robot_webrtc/av/perception/perception_processor.hpp"

namespace robot_webrtc::av
{
namespace
{
uint16_t to_f16(float value)
{
  uint32_t bits = 0;
  std::memcpy(&bits, &value, sizeof(bits));
  const uint32_t sign = (bits >> 16) & 0x8000u;
  int32_t exp = static_cast<int32_t>((bits >> 23) & 0xffu) - 127 + 15;
  uint32_t mant = bits & 0x7fffffu;
  if (exp <= 0) {
    return static_cast<uint16_t>(sign);
  }
  if (exp >= 31) {
    return static_cast<uint16_t>(sign | 0x7c00u);
  }
  return static_cast<uint16_t>(sign | (static_cast<uint32_t>(exp) << 10) | (mant >> 13));
}

void put_f16(std::vector<uint8_t> & bytes, size_t index, float value)
{
  const uint16_t bits = to_f16(value);
  std::memcpy(bytes.data() + index * 2, &bits, 2);
}

PerceptionProcessorConfig test_config()
{
  PerceptionProcessorConfig config;
  config.seg_threads = 1;
  config.seg_simd = false;
  config.seg_worker_affinity = AffinityMode::kNone;
  config.fallback_fx = 600.0;
  config.fallback_fy = 600.0;
  config.fallback_cx = 768.0;
  config.fallback_cy = 432.0;
  config.postprocess.speed_window_s = 0.9;
  config.postprocess.speed_min_coverage = 0.8;
  config.postprocess.speed_min_samples = 6;
  config.postprocess.speed_max_gap_s = 0.25;
  config.postprocess.speed_max_range_m = 20.0;
  config.postprocess.moving_threshold_mps = 0.8;
  return config;
}

void fill_seg_frame(
  PerceptionFrameResult & frame, uint64_t frame_id, int64_t capture_ns,
  int center_x)
{
  frame = PerceptionFrameResult{};
  frame.frame_id = frame_id;
  frame.capture_ts_mono_ns = capture_ns;
  frame.meta.frame_id = frame_id;
  frame.meta.capture_ts_mono_ns = capture_ns;
  frame.meta.ros_stamp_ns = capture_ns;
  frame.meta.width = 1536;
  frame.meta.height = 864;
  frame.meta.crop = CropRect{0, 0, 1536, 864};
  frame.seg_ok = true;
  frame.depth_requested = true;
  frame.seg_transform.mode = InputMode::kLetterbox;
  frame.seg_transform.src_width = 1536;
  frame.seg_transform.src_height = 864;
  frame.seg_transform.dst_width = 64;
  frame.seg_transform.dst_height = 64;
  frame.seg_transform.resized_width = 64;
  frame.seg_transform.resized_height = 36;
  frame.seg_transform.pad_left = 0;
  frame.seg_transform.pad_top = 14;
  frame.seg_transform.scale_x = 64.0 / 1536.0;
  frame.seg_transform.scale_y = 36.0 / 864.0;

  RawTensor det;
  det.name = "detections";
  det.dims = {1, 116, 1};
  det.dtype = TensorDtype::kFloat16;
  det.bytes.assign(116 * 2, 0);
  put_f16(det.bytes, 0, static_cast<float>(center_x));
  put_f16(det.bytes, 1, 30.0f);
  put_f16(det.bytes, 2, 16.0f);
  put_f16(det.bytes, 3, 16.0f);
  put_f16(det.bytes, 4, 0.9f);
  put_f16(det.bytes, 4 + 80, 1.0f);

  RawTensor proto;
  proto.name = "prototypes";
  proto.dims = {1, 16, 16, 32};
  proto.dtype = TensorDtype::kFloat16;
  proto.bytes.assign(16 * 16 * 32 * 2, 0);
  for (int i = 0; i < 16 * 16; ++i) {
    put_f16(proto.bytes, static_cast<size_t>(i) * 32, 1.0f);
  }
  frame.seg.ok = true;
  frame.seg.tensors.push_back(std::move(det));
  frame.seg.tensors.push_back(std::move(proto));

  frame.depth_transform.mode = InputMode::kStretch;
  frame.depth_transform.src_width = 1536;
  frame.depth_transform.src_height = 864;
  frame.depth_transform.dst_width = 8;
  frame.depth_transform.dst_height = 8;
  frame.depth_transform.resized_width = 8;
  frame.depth_transform.resized_height = 8;
}

void add_constant_depth(PerceptionFrameResult & frame, float meters)
{
  RawTensor tensor;
  tensor.name = "depth";
  tensor.dims = {1, 8, 8, 1};
  tensor.dtype = TensorDtype::kInt8;
  tensor.scale = 0.25f;
  tensor.zero_point = -128;
  tensor.bytes.assign(64, 0);
  const int q = static_cast<int>(std::lround(meters / 0.25f)) - 128;
  for (uint8_t & byte : tensor.bytes) {
    byte = static_cast<uint8_t>(static_cast<int8_t>(q));
  }
  frame.depth.ok = true;
  frame.depth.tensors.push_back(std::move(tensor));
  frame.depth_ok = true;
  frame.depth_valid = true;
}

PerceptionPoseInputs identity_poses()
{
  PerceptionPoseInputs poses;
  poses.map_from_base_capture.valid = true;
  poses.map_from_base_capture.rotation = Quatd{};
  poses.base_from_camera.valid = true;
  poses.base_from_camera.rotation = Quatd{};
  poses.map_from_base_publish.valid = true;
  poses.map_from_base_publish.rotation = Quatd{};
  return poses;
}
}  // namespace

TEST(PerceptionPostprocess, PlaneAndTargetFromSyntheticFloor)
{
  const int W = 384;
  const int H = 216;
  std::vector<float> depth(static_cast<size_t>(W) * H, 0.0f);
  for (int y = 0; y < H; ++y) {
    for (int x = 0; x < W; ++x) {
      const double fy = 300.0;
      const double cy = 108.0;
      const double h = 0.8;
      if (y > 108 + 8) {
        depth[static_cast<size_t>(y) * W + x] = static_cast<float>(h * fy / (y - cy));
      }
    }
  }
  GridFrame frame;
  frame.width = W;
  frame.height = H;
  frame.depth = depth.data();
  frame.intrinsics.valid = true;
  frame.intrinsics.fx = 300.0;
  frame.intrinsics.fy = 300.0;
  frame.intrinsics.cx = 192.0;
  frame.intrinsics.cy = 108.0;
  frame.intrinsics.width = W;
  frame.intrinsics.height = H;
  frame.map_from_camera.valid = true;
  Rng rng;
  std::vector<uint8_t> union_mask(static_cast<size_t>(W) * H, 0);
  PostprocessParams params;
  const PlaneEstimate plane = estimate_road_plane(frame, union_mask, rng, params);
  ASSERT_TRUE(plane.valid);
  EXPECT_NEAR(std::abs(plane.n[1]), 1.0, 1e-3);
  EXPECT_NEAR(plane.d0, 0.8, 1e-2);

  GridDetection det;
  det.track_id = 7;
  det.cls = 2;
  det.conf = 0.9f;
  det.box_grid[0] = 150.0;
  det.box_grid[1] = 120.0;
  det.box_grid[2] = 220.0;
  det.box_grid[3] = 180.0;
  det.mask_x0 = 150;
  det.mask_y0 = 120;
  det.mask_w = 70;
  det.mask_h = 60;
  det.mask.assign(70 * 60, 1);
  const Target3D target = estimate_target_3d(frame, det, plane, params);
  ASSERT_TRUE(target.valid);
  EXPECT_GT(target.z_e, 1.0);
  EXPECT_GT(target.pos_map.z, 1.0);
}

TEST(PerceptionPostprocess, TheilSenUsesTrueSampleTimes)
{
  std::vector<TrackSample> samples;
  for (int i = 0; i < 12; ++i) {
    const double t = i * 0.1;
    samples.push_back(TrackSample{t, 2.0 * t, 0.0, 5.0});
  }
  PostprocessParams params;
  params.speed_window_s = 1.2;
  params.speed_min_samples = 6;
  params.speed_min_coverage = 0.8;
  params.speed_max_gap_s = 0.25;
  params.horizontal_axis_a = 0;
  params.horizontal_axis_b = 1;
  const SpeedEst speed = estimate_theil_sen_speed(samples, 1.1, 3, params);
  ASSERT_TRUE(speed.valid);
  EXPECT_NEAR(speed.v.x, 2.0, 1e-9);
  EXPECT_NEAR(speed.v.y, 0.0, 1e-9);
  EXPECT_NEAR(speed.speed_mps, 2.0, 1e-9);
  EXPECT_EQ(speed.samples, 12);
}

TEST(ByteTrack, KeepsIdAcrossLowScoreAndReportsLost)
{
  ByteTracker tracker;
  double t = 0.0;
  std::vector<TrackerOutput> out;
  for (int i = 0; i < 3; ++i) {
    TrackerInput in;
    in.box[0] = 100.0 + i * 4.0;
    in.box[1] = 100.0;
    in.box[2] = 140.0 + i * 4.0;
    in.box[3] = 160.0;
    in.score = 0.9f;
    in.cls = 0;
    in.source_index = i;
    out = tracker.update({in}, t);
    t += 0.1;
    ASSERT_EQ(out.size(), 1u);
    EXPECT_EQ(out[0].track_id, 1);
    EXPECT_EQ(out[0].state, TrackState::kActive);
  }
  // Low-score detection still updates the existing track (stage two).
  TrackerInput low;
  low.box[0] = 110.0;
  low.box[1] = 100.0;
  low.box[2] = 150.0;
  low.box[3] = 160.0;
  low.score = 0.15f;
  low.cls = 0;
  low.source_index = 0;
  out = tracker.update({low}, t);
  ASSERT_EQ(out.size(), 1u);
  EXPECT_EQ(out[0].state, TrackState::kActive);
  // Missing detection: retained as lost within 0.5 s, then dropped.
  t += 0.2;
  out = tracker.update({}, t);
  ASSERT_EQ(out.size(), 1u);
  EXPECT_EQ(out[0].state, TrackState::kLost);
  t += 0.4;
  out = tracker.update({}, t);
  EXPECT_TRUE(out.empty());
}

TEST(PerceptionCompensation, EgoOnlyAndCvPredictionWithDecayAndGate)
{
  CompensationPolicy policy;
  CompensationInput input;
  input.pos_map_capture = Vec3d{1.0, 0.0, 5.0};
  input.capture_ts_s = 10.0;
  input.last_observation_ts_s = 10.0;
  input.vel_world = Vec3d{1.0, 0.0, 0.0};
  input.vel_sigma_mps = 0.1;
  input.velocity_valid = true;
  input.moving = true;
  input.intrinsics.valid = true;
  input.intrinsics.fx = 600.0;
  input.intrinsics.fy = 600.0;
  input.intrinsics.cx = 768.0;
  input.intrinsics.cy = 432.0;
  input.intrinsics.width = 1536;
  input.intrinsics.height = 864;
  input.map_from_base_publish.valid = true;
  input.base_from_camera.valid = true;
  input.has_pose = true;
  const int64_t publish_ns = 10'100'000'000LL;  // +100 ms
  const CompensationResult res = compensate_target(input, policy, publish_ns);
  EXPECT_EQ(std::string(res.comp_mode), "ego_cv");
  // Velocity decays with age since the last observation (tau = 0.5 s).
  EXPECT_NEAR(res.pred_pos_map.x, 1.0 + 0.1 * std::exp(-0.1 / 0.5), 1e-6);
  EXPECT_NEAR(res.decay_factor, std::exp(-0.1 / 0.5), 1e-6);
  EXPECT_TRUE(res.predicted);
  EXPECT_TRUE(res.predict_valid);
  // Stationary / below-threshold target: ego-only compensation must not apply
  // the measured velocity (even if it is non-zero), and uses the class prior
  // uncertainty rather than the measured velocity sigma.
  input.moving = false;
  input.vel_world = Vec3d{1.0, 0.0, 0.0};
  const CompensationResult ego = compensate_target(input, policy, publish_ns);
  EXPECT_EQ(std::string(ego.comp_mode), "ego");
  EXPECT_FALSE(ego.predicted);
  EXPECT_NEAR(ego.pred_pos_map.x, 1.0, 1e-9);
  EXPECT_GT(ego.residual_sigma_m, 0.1);
  // Prediction stops after one second without observations.
  input.moving = true;
  input.vel_world = Vec3d{1.0, 0.0, 0.0};
  input.last_observation_ts_s = 9.0;
  const CompensationResult stale = compensate_target(input, policy, publish_ns);
  EXPECT_FALSE(stale.predict_valid);
  EXPECT_EQ(std::string(stale.gate), "hide");
  EXPECT_EQ(std::string(stale.omit_reason), "stale");
  // No velocity: live overlay omitted, map position retained.
  CompensationInput fresh = input;
  fresh.velocity_valid = false;
  fresh.last_observation_ts_s = 10.0;
  const CompensationResult none = compensate_target(fresh, policy, publish_ns);
  EXPECT_EQ(std::string(none.omit_reason), "no_velocity");
  EXPECT_EQ(std::string(none.gate), "hide");
  EXPECT_NEAR(none.pred_pos_map.x, 1.0, 1e-9);
  // Projection out of frame is gated off.
  CompensationInput behind = input;
  behind.pos_map_capture = Vec3d{0.0, 0.0, 5.0};
  behind.velocity_valid = false;
  behind.last_observation_ts_s = 10.0;
  behind.map_from_base_publish.translation = Vec3d{0.0, 0.0, 20.0};
  const CompensationResult oof = compensate_target(behind, policy, publish_ns);
  EXPECT_TRUE(oof.out_of_fov || oof.pred_pos_camera.z <= 0.0);
}

TEST(PerceptionCodec, RleRoundTripAndHeader)
{
  std::vector<uint8_t> mask = {0, 0, 1, 1, 1, 0, 1, 0, 0, 1};
  const std::vector<uint8_t> encoded = rle_encode_mask(mask.data(), mask.size());
  std::vector<uint8_t> decoded;
  ASSERT_TRUE(rle_decode_mask(encoded.data(), encoded.size(), mask.size(), decoded));
  EXPECT_EQ(decoded, mask);
  EXPECT_FALSE(rle_decode_mask(encoded.data(), encoded.size(), mask.size() + 1, decoded));
}

TEST(PerceptionCodec, OversizedPayloadDegradesExplicitlyWithin64Kb)
{
  PerceptionMessage msg;
  msg.frame_id = 5;
  msg.capture_ts_ns = 10'000'000'000LL;
  msg.fusion_ts_ns = 10'050'000'000LL;
  msg.publish_ts_ns = 10'060'000'000LL;
  msg.seg_valid = true;
  msg.depth_valid = true;
  msg.depth_frame_id = 5;
  msg.depth_age_ms = 60.0;
  msg.depth.valid = true;
  msg.depth.width = 192;
  msg.depth.height = 108;
  msg.depth.mm.assign(192 * 108, 5000);
  msg.depth.frame_id = 5;
  msg.comp_mode = "ego";
  for (int i = 0; i < 80; ++i) {
    PerceptionObjectMessage obj;
    obj.track_id = i + 1;
    obj.class_id = 0;
    obj.class_name = "person";
    obj.confidence = 0.3f + 0.001f * i;
    obj.state = "active";
    obj.box[2] = 100.0;
    obj.box[3] = 100.0;
    obj.mask.present = true;
    obj.mask.x0 = 0;
    obj.mask.y0 = 0;
    obj.mask.w = 160;
    obj.mask.h = 160;
    obj.mask.data.assign(160 * 160, 0);
    for (int y = 20; y < 140; ++y) {
      for (int x = 20 + (i % 40); x < 120 + (i % 40); ++x) {
        obj.mask.data[static_cast<size_t>(y) * 160 + x] = 1;
      }
    }
    msg.objects.push_back(std::move(obj));
  }
  PerceptionSerializationResult result;
  serialize_perception_message(msg, PerceptionSerializeLimits{}, result);
  ASSERT_TRUE(result.ok) << result.error;
  EXPECT_LE(result.bytes.size(), 65536u);
  EXPECT_TRUE(result.degraded);
  PerceptionHeader header;
  size_t offset = 0;
  ASSERT_TRUE(
    parse_perception_header(result.bytes.data(), result.bytes.size(), header, offset));
  EXPECT_EQ(header.frame_id, 5u);
  EXPECT_EQ(header.schema_version, 1u);
  EXPECT_NE(header.flags & kPerceptionFlagDegraded, 0u);
  EXPECT_LE(header.depth_width, 192u);
  EXPECT_LE(header.depth_height, 108u);
  EXPECT_GE(header.object_count, 1u);
  EXPECT_LE(header.object_count, 80u);
}

TEST(PerceptionProcessor, FusesSameFrameAndPublishesTenHzMessages)
{
  PerceptionProcessorConfig config = test_config();
  int64_t fake_now = 10'000'000'000LL;
  config.now_fn = [&fake_now]() {return fake_now;};
  PerceptionProcessor processor(config);
  PerceptionPoseInputs poses = identity_poses();
  PerceptionProcessorOutput out;
  bool saw_valid_velocity = false;
  bool saw_predicted = false;
  for (int i = 0; i < 10; ++i) {
    const int64_t capture_ns = 10'000'000'000LL + i * 100'000'000LL;
    PerceptionFrameResult frame;
    fill_seg_frame(frame, static_cast<uint64_t>(i + 1), capture_ns, 20 + i);
    add_constant_depth(frame, 5.0f);
    fake_now = capture_ns + 50'000'000LL;
    const bool published = processor.process(
      std::move(frame), poses, fake_now, out);
    ASSERT_TRUE(published) << out.error;
    ASSERT_TRUE(out.published);
    ASSERT_LE(out.message.size(), 65536u);
    PerceptionHeader header;
    size_t offset = 0;
    ASSERT_TRUE(
      parse_perception_header(out.message.data(), out.message.size(), header, offset));
    EXPECT_EQ(header.frame_id, static_cast<uint64_t>(i + 1));
    EXPECT_EQ(header.object_count, 1u);
    EXPECT_EQ(header.depth_width, 192u);
    EXPECT_EQ(header.depth_height, 108u);
    EXPECT_NE(header.flags & kPerceptionFlagDepthValid, 0u);
    EXPECT_NE(header.flags & kPerceptionFlagSegValid, 0u);
    const std::string text(
      out.message.begin() + static_cast<std::ptrdiff_t>(offset),
      out.message.begin() + static_cast<std::ptrdiff_t>(offset + header.metadata_bytes));
    EXPECT_NE(text.find("\"has_3d\":true"), std::string::npos);
    EXPECT_NE(text.find("\"depth_age_ms\":50.00"), std::string::npos);
    EXPECT_NE(text.find("\"mask\":{"), std::string::npos);
    if (text.find("\"vel_state\":\"valid\"") != std::string::npos) {
      saw_valid_velocity = true;
    }
    if (text.find("\"comp_mode\":\"ego_cv\"") != std::string::npos) {
      saw_predicted = true;
    }
  }
  EXPECT_TRUE(saw_valid_velocity);
  EXPECT_TRUE(saw_predicted);
  const PerceptionProcessorStats stats = processor.stats();
  EXPECT_EQ(stats.frames_published, 10u);
  EXPECT_EQ(stats.frames_in, 10u);
  EXPECT_EQ(stats.depth_valid_frames, 10u);
  EXPECT_EQ(stats.plane_valid_frames, 0u);  // constant depth is not a floor plane
  EXPECT_GE(stats.objects_with_3d, 10u);
  EXPECT_GT(stats.publish_ms_p95, 40.0);
  EXPECT_LE(stats.publish_ms_p95, 100.0);
  EXPECT_GE(stats.publish_ms_p99, stats.publish_ms_p95);
  EXPECT_GE(stats.seg_ms_p99, stats.seg_ms_p95);
  EXPECT_GE(stats.depth_ms_p99, stats.depth_ms_p95);
  EXPECT_GE(stats.postprocess_ms_p95, stats.postprocess_ms_p50);
  EXPECT_GE(stats.postprocess_ms_p99, stats.postprocess_ms_p95);
  EXPECT_GE(stats.fusion_ms_p95, stats.fusion_ms_p50);
  EXPECT_GE(stats.fusion_ms_p99, stats.fusion_ms_p95);
  EXPECT_LE(stats.max_message_bytes, 65536u);
}

TEST(PerceptionProcessor, DepthMissingPublishesSegOnlyAndRecoveryResetsVelocity)
{
  PerceptionProcessorConfig config = test_config();
  int64_t fake_now = 10'000'000'000LL;
  config.now_fn = [&fake_now]() {return fake_now;};
  PerceptionProcessor processor(config);
  PerceptionPoseInputs poses = identity_poses();
  PerceptionProcessorOutput out;
  auto run = [&](int index, bool with_depth, PerceptionHeader & header,
      std::string & text) {
      const int64_t capture_ns = 10'000'000'000LL + index * 100'000'000LL;
      PerceptionFrameResult frame;
      fill_seg_frame(frame, static_cast<uint64_t>(index + 1), capture_ns, 20 + index);
      if (with_depth) {
        add_constant_depth(frame, 5.0f);
      }
      fake_now = capture_ns + 40'000'000LL;
      const bool ok = processor.process(std::move(frame), poses, fake_now, out);
      ASSERT_TRUE(ok);
      size_t offset = 0;
      ASSERT_TRUE(
        parse_perception_header(out.message.data(), out.message.size(), header, offset));
      text.assign(
        out.message.begin() + static_cast<std::ptrdiff_t>(offset),
        out.message.begin() + static_cast<std::ptrdiff_t>(offset + header.metadata_bytes));
    };
  PerceptionHeader header;
  std::string text;
  for (int i = 0; i < 6; ++i) {
    run(i, true, header, text);
  }
  {
    run(6, false, header, text);
    EXPECT_EQ(header.flags & kPerceptionFlagDepthValid, 0u);
    EXPECT_EQ(header.depth_bytes, 0u);
    EXPECT_EQ(header.object_count, 1u);
    EXPECT_NE(text.find("\"depth_valid\":false"), std::string::npos);
    EXPECT_NE(text.find("\"has_3d\":false"), std::string::npos);
    EXPECT_NE(text.find("\"omit_reason\":\"depth_missing\""), std::string::npos);
    EXPECT_NE(text.find("\"mask\":{"), std::string::npos);
    EXPECT_NE(text.find("\"comp_mode\":\"none\""), std::string::npos);
  }
  {
    run(7, true, header, text);
    EXPECT_NE(header.flags & kPerceptionFlagDepthValid, 0u);
    EXPECT_NE(text.find("\"vel_state\":\"none\""), std::string::npos);
  }
  const PerceptionProcessorStats stats = processor.stats();
  EXPECT_EQ(stats.depth_missing_frames, 1u);
  EXPECT_EQ(stats.depth_recovery_resets, 1u);
}

TEST(PerceptionProcessor, FusionStageCountsOnlyFramesWhereFusionRan)
{
  PerceptionProcessorConfig config = test_config();
  int64_t fake_now = 10'000'000'000LL;
  config.now_fn = [&fake_now]() {return fake_now;};
  PerceptionProcessor processor(config);
  PerceptionPoseInputs poses = identity_poses();
  PerceptionProcessorOutput out;
  PerceptionFrameResult frame;
  const int64_t capture_ns = 10'000'000'000LL;
  fill_seg_frame(frame, 1, capture_ns, 20);
  // No depth: seg decode still runs, but 3D fusion cannot and must not add a
  // fabricated zero-duration sample.
  fake_now = capture_ns + 40'000'000LL;
  ASSERT_TRUE(processor.process(std::move(frame), poses, fake_now, out));
  const PerceptionProcessorStats stats = processor.stats();
  EXPECT_EQ(stats.frames_published, 1u);
  EXPECT_EQ(stats.postprocess_ms_count, 1u);
  EXPECT_EQ(stats.fusion_ms_count, 0u);
  EXPECT_DOUBLE_EQ(stats.fusion_ms_p50, 0.0);
  EXPECT_DOUBLE_EQ(stats.fusion_ms_p95, 0.0);
  EXPECT_EQ(stats.publish_ms_count, 1u);
}

TEST(PerceptionProcessor, PublishesDisplayStrategyAndContractFields)
{
  PerceptionProcessorConfig config = test_config();
  int64_t fake_now = 10'050'000'000LL;
  config.now_fn = [&fake_now]() {return fake_now;};
  PerceptionProcessor processor(config);
  PerceptionPoseInputs poses = identity_poses();
  poses.map_from_base_capture.translation = Vec3d{0.25, 0.0, 0.5};
  poses.map_from_base_publish.translation = Vec3d{0.30, 0.0, 0.55};
  poses.base_from_camera.translation = Vec3d{0.1, 0.0, 0.2};
  PerceptionFrameResult frame;
  fill_seg_frame(frame, 11, 10'000'000'000LL, 20);
  add_constant_depth(frame, 5.0f);
  frame.meta.eis.valid = true;
  frame.meta.eis.lookahead_frames = 0;
  frame.meta.eis.source_crop = CropRect{192, 108, 1536, 864};
  frame.meta.eis.calibration_version = "cal-v1";
  for (int i = 0; i < 9; ++i) {
    frame.meta.eis.virtual_rotation[i] = (i % 4 == 0) ? 1.0f : 0.0f;
  }
  PerceptionProcessorOutput out;
  ASSERT_TRUE(processor.process(std::move(frame), poses, fake_now, out));
  PerceptionHeader header;
  size_t offset = 0;
  ASSERT_TRUE(
    parse_perception_header(out.message.data(), out.message.size(), header, offset));
  const std::string text(
    out.message.begin() + static_cast<std::ptrdiff_t>(offset),
    out.message.begin() + static_cast<std::ptrdiff_t>(offset + header.metadata_bytes));
  // Frame-level contract: same-frame capture/fusion/publish timestamps, depth
  // age, depth validity/id and compensation mode are all present.
  EXPECT_NE(text.find("\"capture_ts_us\":10000000"), std::string::npos);
  EXPECT_NE(text.find("\"publish_ts_us\":"), std::string::npos);
  EXPECT_NE(text.find("\"depth_valid\":true"), std::string::npos);
  EXPECT_NE(text.find("\"depth_frame_id\":11"), std::string::npos);
  EXPECT_NE(text.find("\"depth_age_ms\":50.00"), std::string::npos);
  EXPECT_NE(text.find("\"comp_mode\":"), std::string::npos);
  EXPECT_NE(text.find("\"input_width\":8"), std::string::npos);
  EXPECT_NE(text.find("\"mode\":\"stretch\""), std::string::npos);
  // Display strategy data: capture/publish ego, base<-camera, EIS crop/rotation,
  // gate/omit fields and per-object velocity/prediction uncertainty.
  EXPECT_NE(text.find("\"ego\":{\"capture\":{\"valid\":true"), std::string::npos);
  EXPECT_NE(text.find("\"publish\":{\"valid\":true"), std::string::npos);
  EXPECT_NE(text.find("\"base_from_camera\":{\"valid\":true"), std::string::npos);
  EXPECT_NE(text.find("\"lookahead_frames\":0"), std::string::npos);
  EXPECT_NE(text.find("\"source_crop\":[192,108,1536,864]"), std::string::npos);
  EXPECT_NE(text.find("\"comp_policy\":{\"solid_px\":2.00"), std::string::npos);
  EXPECT_NE(text.find("\"pos_map_capture\":["), std::string::npos);
  EXPECT_NE(text.find("\"pred_pos_map\":["), std::string::npos);
  EXPECT_NE(text.find("\"pred_residual_px\":"), std::string::npos);
  EXPECT_NE(text.find("\"pos_sigma_m\":0.500"), std::string::npos);
  EXPECT_NE(text.find("\"localization_sigma_m\":0.500"), std::string::npos);
  EXPECT_NE(text.find("\"uncertainty_model\":\"ticket05-fixture-prior-v1\""), std::string::npos);
  EXPECT_NE(text.find("\"vel_window_s\":0.90"), std::string::npos);
  EXPECT_NE(text.find("\"v_max_prior_mps\":3.00"), std::string::npos);
  EXPECT_NE(text.find("\"align_target_ts_us\":"), std::string::npos);
  EXPECT_NE(text.find("\"decay_factor\":"), std::string::npos);
  EXPECT_NE(text.find("\"gate\":"), std::string::npos);
  EXPECT_NE(text.find("\"omit_reason\":"), std::string::npos);
  EXPECT_LE(out.message.size(), 65536u);
}

TEST(PerceptionProcessor, TtlExpiredResultIsDroppedAndCounted)
{
  PerceptionProcessorConfig config = test_config();
  int64_t fake_now = 10'400'000'000LL;
  config.now_fn = [&fake_now]() {return fake_now;};
  PerceptionProcessor processor(config);
  PerceptionPoseInputs poses = identity_poses();
  PerceptionFrameResult frame;
  fill_seg_frame(frame, 1, 10'000'000'000LL, 20);
  add_constant_depth(frame, 5.0f);
  PerceptionProcessorOutput out;
  EXPECT_FALSE(processor.process(std::move(frame), poses, fake_now, out));
  EXPECT_EQ(std::string(out.error), "perception result expired (ttl)");
  EXPECT_EQ(processor.stats().frames_dropped_ttl, 1u);
}
}  // namespace robot_webrtc::av
