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

#include <cstdint>
#include <string>

#include "robot_webrtc/av/webrtc/frame_meta.hpp"

namespace
{
using robot_webrtc::av::FrameMeta;
using robot_webrtc::av::FrameMetaRecord;
using robot_webrtc::av::FrameMetaRingBuffer;
using robot_webrtc::av::PoseStamped;
using robot_webrtc::av::VideoAccessUnit;
using robot_webrtc::av::make_frame_meta_record;
using robot_webrtc::av::rtp_timestamp_from_capture_mono_ns;

FrameMetaRecord make_record(uint64_t id, int64_t capture_ns)
{
  FrameMetaRecord record;
  record.frame_id = id;
  record.capture_ts_mono_ns = capture_ns;
  record.rtp_timestamp = rtp_timestamp_from_capture_mono_ns(capture_ns);
  return record;
}

TEST(FrameMetaBufferTest, RtpTimestampScalesMonotonicClockTo90kHzAndWraps)
{
  EXPECT_EQ(rtp_timestamp_from_capture_mono_ns(0), 0u);
  EXPECT_EQ(rtp_timestamp_from_capture_mono_ns(-5), 0u);
  EXPECT_EQ(rtp_timestamp_from_capture_mono_ns(1'000'000'000LL), 90'000u);
  EXPECT_EQ(rtp_timestamp_from_capture_mono_ns(1'500'000'000LL), 135'000u);
  EXPECT_EQ(rtp_timestamp_from_capture_mono_ns(10'000'000'000LL + 500'000'000LL), 945'000u);
  // 47,722 s at 90 kHz exceeds 32 bits by 12,704 ticks; the RTP field wraps.
  EXPECT_EQ(rtp_timestamp_from_capture_mono_ns(47'722'000'000'000LL), 12'704u);
}

TEST(FrameMetaBufferTest, RecordCarriesCaptureMetaEisCropAndPoses)
{
  VideoAccessUnit unit;
  unit.frame_id = 9;
  unit.sequence = 3;
  unit.capture_ts_mono_ns = 2'000'000'000LL;
  unit.ros_stamp_ns = 2'500'000'000LL;
  unit.done_ts_mono_ns = 2'080'000'000LL;
  unit.width = 1536;
  unit.height = 864;
  unit.keyframe = true;
  unit.meta.frame_id = 9;
  unit.meta.sequence = 3;
  unit.meta.capture_ts_mono_ns = 2'000'000'000LL;
  unit.meta.ros_stamp_ns = 2'500'000'000LL;
  unit.meta.width = 1536;
  unit.meta.height = 864;
  unit.meta.camera_model = "imx415_cam0";
  unit.meta.ros_frame_id = "mix415_optical_frame";
  unit.meta.calibration_version = "cal-v1";
  unit.meta.eis.valid = true;
  unit.meta.eis.k_stab[0] = 1200.0F;
  unit.meta.eis.virtual_rotation[2] = 0.25F;
  unit.meta.eis.source_crop = robot_webrtc::av::CropRect{192, 108, 1536, 864};
  unit.meta.eis.warp_rows = 9;
  unit.meta.eis.calibration_version = "eis-v3";
  PoseStamped map_pose;
  map_pose.valid = true;
  map_pose.target_frame = "map";
  map_pose.source_frame = "base_link";
  map_pose.translation[0] = 2.0;
  PoseStamped camera_pose;
  camera_pose.valid = true;
  camera_pose.target_frame = "base_link";
  camera_pose.source_frame = "mix415_optical_frame";

  const FrameMetaRecord record = make_frame_meta_record(unit, map_pose, camera_pose);
  EXPECT_EQ(record.frame_id, 9u);
  EXPECT_EQ(record.sequence, 3u);
  EXPECT_EQ(record.rtp_timestamp, 180'000u);
  EXPECT_EQ(record.capture_ts_mono_ns, 2'000'000'000LL);
  EXPECT_EQ(record.encode_done_ts_mono_ns, 2'080'000'000LL);
  EXPECT_EQ(record.width, 1536u);
  EXPECT_EQ(record.height, 864u);
  EXPECT_TRUE(record.keyframe);
  EXPECT_EQ(record.camera_model, "imx415_cam0");
  EXPECT_EQ(record.k_stab_version, "eis-v3");
  EXPECT_TRUE(record.eis_valid);
  EXPECT_FLOAT_EQ(record.k_stab[0], 1200.0F);
  EXPECT_FLOAT_EQ(record.virtual_rotation[2], 0.25F);
  EXPECT_EQ(record.source_crop.width, 1536u);
  EXPECT_EQ(record.warp_rows, 9u);
  EXPECT_TRUE(record.map_from_base.valid);
  EXPECT_DOUBLE_EQ(record.map_from_base.translation[0], 2.0);
  EXPECT_TRUE(record.base_from_camera.valid);
  EXPECT_EQ(record.map_from_base.target_frame, "map");
}

TEST(FrameMetaBufferTest, RingKeepsWindowAndCapacityAndFindsByRtpWithWrap)
{
  FrameMetaRingBuffer ring(1'000'000'000LL, 3);
  ring.push(make_record(1, 1'000'000'000LL));
  ring.push(make_record(2, 1'500'000'000LL));
  ring.push(make_record(3, 2'000'000'000LL));
  EXPECT_EQ(ring.size(), 3u);
  ring.push(make_record(4, 2'500'000'000LL));
  EXPECT_EQ(ring.size(), 3u);
  FrameMetaRecord out;
  ASSERT_TRUE(ring.latest(out));
  EXPECT_EQ(out.frame_id, 4u);
  // Oldest record is outside the 1 s window.
  EXPECT_FALSE(
    ring.find_by_rtp_timestamp(
      rtp_timestamp_from_capture_mono_ns(1'000'000'000LL), out));
  EXPECT_TRUE(
    ring.find_by_rtp_timestamp(
      rtp_timestamp_from_capture_mono_ns(2'500'000'000LL), out));
  EXPECT_EQ(out.frame_id, 4u);
  EXPECT_TRUE(ring.find_by_capture_ts(1'900'000'000LL, out));
  EXPECT_EQ(out.frame_id, 3u);
  // Tolerance selects the nearest tick inside the band.
  EXPECT_TRUE(ring.find_by_rtp_timestamp(out.rtp_timestamp + 3, out, 5));
  ring.clear();
  EXPECT_EQ(ring.size(), 0u);
  EXPECT_FALSE(ring.latest(out));
}

TEST(FrameMetaBufferTest, RingFindByRtpTimestampHandles32BitWrap)
{
  FrameMetaRingBuffer ring;
  FrameMetaRecord before;
  before.frame_id = 10;
  before.capture_ts_mono_ns = 47'722'000'000'000LL;
  before.rtp_timestamp = 4'294'967'290u;
  FrameMetaRecord after;
  after.frame_id = 11;
  after.capture_ts_mono_ns = 47'722'100'000'000LL;
  after.rtp_timestamp = 10u;
  ring.push(before);
  ring.push(after);
  FrameMetaRecord out;
  ASSERT_TRUE(ring.find_by_rtp_timestamp(4'294'967'292u, out, 5));
  EXPECT_EQ(out.frame_id, 10u);
  ASSERT_TRUE(ring.find_by_rtp_timestamp(8u, out, 5));
  EXPECT_EQ(out.frame_id, 11u);
}
}  // namespace
