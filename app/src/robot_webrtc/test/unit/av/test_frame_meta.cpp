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

#include "robot_webrtc/common/time/clock.hpp"
#include "robot_webrtc/av/frame/frame_meta.hpp"

namespace
{
using robot_webrtc::av::CaptureMetaParams;
using robot_webrtc::common::ClockOffsetEstimator;
using robot_webrtc::av::CropRect;
using robot_webrtc::av::frame_meta_consistent;
using robot_webrtc::av::crop_is_full_frame;
using robot_webrtc::av::make_capture_meta;

CaptureMetaParams valid_params()
{
  CaptureMetaParams params;
  params.frame_id = 42;
  params.sequence = 7;
  params.capture_ts_mono_ns = 10'000'000'000LL;
  params.clock_offset_ns = 1'700'000'000'000'000'000LL;
  params.width = 1920;
  params.height = 1080;
  params.stride = 1920;
  params.aligned_height = 1088;
  params.uv_offset = 1920u * 1088u;
  params.buffer_bytes = params.uv_offset * 3 / 2;
  params.ros_frame_id = "mix415_optical_frame";
  params.camera_model = "imx415_cam0";
  params.calibration_version = "calib-2026-12";
  return params;
}
}  // namespace

TEST(FrameMeta, CaptureMetaCarriesIdentityAndGeometry)
{
  const auto meta = make_capture_meta(valid_params());
  EXPECT_EQ(meta.frame_id, 42u);
  EXPECT_EQ(meta.sequence, 7u);
  EXPECT_EQ(meta.capture_ts_mono_ns, 10'000'000'000LL);
  EXPECT_EQ(meta.ros_stamp_ns, 10'000'000'000LL + 1'700'000'000'000'000'000LL);
  EXPECT_EQ(meta.width, 1920u);
  EXPECT_EQ(meta.height, 1080u);
  EXPECT_EQ(meta.stride, 1920u);
  EXPECT_EQ(meta.aligned_height, 1088u);
  EXPECT_EQ(meta.uv_offset, 1920u * 1088u);
  EXPECT_EQ(meta.buffer_bytes, 3'133'440u);
  EXPECT_EQ(meta.format, robot_webrtc::av::PixelFormat::NV12);
  EXPECT_EQ(std::string(robot_webrtc::av::pixel_format_name(meta.format)), "nv12");
  EXPECT_EQ(meta.ros_frame_id, "mix415_optical_frame");
  EXPECT_EQ(meta.camera_model, "imx415_cam0");
  EXPECT_EQ(meta.calibration_version, "calib-2026-12");
  EXPECT_TRUE(meta.crop == (CropRect{0, 0, 1920, 1080}));
  EXPECT_TRUE(crop_is_full_frame(meta));
  EXPECT_FALSE(meta.eis.valid);
  EXPECT_EQ(meta.eis.matrix[0], 1.0f);
  EXPECT_EQ(meta.eis.matrix[4], 1.0f);
  EXPECT_EQ(meta.eis.matrix[8], 1.0f);
  EXPECT_EQ(meta.eis_done_ts_mono_ns, 0);
  EXPECT_TRUE(frame_meta_consistent(meta));
}

TEST(FrameMeta, RejectsInconsistentGeometry)
{
  auto params = valid_params();
  params.stride = 1921;
  EXPECT_FALSE(frame_meta_consistent(make_capture_meta(params)));

  params = valid_params();
  params.aligned_height = 1072;
  params.uv_offset = 1920u * 1072u;
  params.buffer_bytes = params.uv_offset * 3 / 2;
  EXPECT_FALSE(frame_meta_consistent(make_capture_meta(params)));

  params = valid_params();
  params.buffer_bytes -= 1;
  EXPECT_FALSE(frame_meta_consistent(make_capture_meta(params)));

  params = valid_params();
  params.frame_id = 0;
  EXPECT_FALSE(frame_meta_consistent(make_capture_meta(params)));

  auto meta = make_capture_meta(valid_params());
  meta.crop = CropRect{100, 100, 1920, 1080};
  EXPECT_FALSE(frame_meta_consistent(meta));
  meta.crop = CropRect{0, 0, 0, 0};
  EXPECT_FALSE(frame_meta_consistent(meta));
}

TEST(ClockOffset, MedianOfSamples)
{
  int64_t mono = 1'000'000;
  const int64_t base_offset = 5'000'000'000LL;
  int call = 0;
  ClockOffsetEstimator estimator(
    [&]() {return mono + base_offset + (call++ % 2 == 0 ? 100 : -100);},
    [&]() {return mono;},
    5);
  const int64_t offset = estimator.refresh();
  // Samples: 5100, 4900, 5100, 4900, 5100 -> sorted median 5100.
  EXPECT_EQ(offset, base_offset + 100);
  EXPECT_EQ(estimator.offset_ns(), offset);
}
