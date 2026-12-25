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
#include <gtest/gtest.h>

#include <cstdint>
#include <cstring>
#include <memory>
#include <string>
#include <vector>

#include "encode_test_support.hpp"
#include "robot_webrtc/av/encode/video_scaler.hpp"
#include "robot_webrtc/av/frame/dma_buffer.hpp"
#include "robot_webrtc/av/frame/frame_pool.hpp"
#include "robot_webrtc/features.hpp"

namespace
{
using robot_webrtc::av::FrameLease;
using robot_webrtc::av::VideoScaler;
using robot_webrtc::av::VideoScalerConfig;
using robot_webrtc::av::align16;
using robot_webrtc::av::make_nv12_video_scaler;
using robot_webrtc::av::scale_nv12_software;
using robot_webrtc::av::test::TestFrameSource;

void fill_constant(FrameLease & lease, uint8_t y, uint8_t u, uint8_t v)
{
  auto * data = static_cast<uint8_t *>(lease.data());
  const auto & meta = lease.meta();
  for (uint32_t row = 0; row < meta.aligned_height; ++row) {
    std::memset(data + row * meta.stride, y, meta.width);
  }
  for (uint32_t row = 0; row < meta.aligned_height / 2; ++row) {
    uint8_t * uv = data + meta.uv_offset + row * meta.stride;
    for (uint32_t x = 0; x < meta.width; x += 2) {
      uv[x] = u;
      uv[x + 1] = v;
    }
  }
}

void check_constant(
  const FrameLease & lease, uint32_t width, uint32_t height, uint8_t y,
  uint8_t u, uint8_t v)
{
  const auto & meta = lease.meta();
  EXPECT_EQ(meta.width, width);
  EXPECT_EQ(meta.height, height);
  EXPECT_EQ(meta.stride, align16(width));
  EXPECT_EQ(meta.aligned_height, align16(height));
  EXPECT_EQ(meta.uv_offset, static_cast<size_t>(meta.stride) * meta.aligned_height);
  const auto * data = static_cast<const uint8_t *>(lease.data());
  for (uint32_t row = 0; row < height; ++row) {
    for (uint32_t x = 0; x < width; ++x) {
      ASSERT_EQ(data[row * meta.stride + x], y) << row << "," << x;
    }
  }
  for (uint32_t row = 0; row < height / 2; ++row) {
    const uint8_t * uv = data + meta.uv_offset + row * meta.stride;
    for (uint32_t x = 0; x < width; x += 2) {
      ASSERT_EQ(uv[x], u) << row << "," << x;
      ASSERT_EQ(uv[x + 1], v) << row << "," << x;
    }
  }
}

TEST(VideoScalerTest, SoftwareScalerPreservesFrameIdentityAndConstantColor)
{
  TestFrameSource source;
  FrameLease input = source.acquire(5'000'000'000LL);
  ASSERT_TRUE(input.valid());
  fill_constant(input, 100, 50, 200);

  VideoScalerConfig config;
  config.prefer_hardware = false;
  std::string error;
  auto scaler = make_nv12_video_scaler(config, error);
  ASSERT_TRUE(scaler) << error;
  EXPECT_STREQ(scaler->name(), "software");

  FrameLease output;
  ASSERT_TRUE(scaler->scale(input, 32, 24, output, error)) << error;
  ASSERT_TRUE(output.valid());
  check_constant(output, 32, 24, 100, 50, 200);
  EXPECT_EQ(output.meta().frame_id, input.meta().frame_id);
  EXPECT_EQ(output.meta().capture_ts_mono_ns, input.meta().capture_ts_mono_ns);
  EXPECT_EQ(output.meta().ros_stamp_ns, input.meta().ros_stamp_ns);
  EXPECT_EQ(output.meta().camera_model, input.meta().camera_model);
  EXPECT_EQ(output.meta().crop.width, 32u);
  EXPECT_EQ(output.meta().crop.height, 24u);
  EXPECT_EQ(output.meta().ros_frame_id, input.meta().ros_frame_id);
  // The scaled lease keeps its own buffer alive after the source is released.
  input = FrameLease();
  const auto * data = static_cast<const uint8_t *>(output.data());
  EXPECT_EQ(data[0], 100);
}

TEST(VideoScalerTest, SoftwareScalerHandlesGeometryChangeAfterRelease)
{
  TestFrameSource source;
  VideoScalerConfig config;
  config.prefer_hardware = false;
  std::string error;
  auto scaler = make_nv12_video_scaler(config, error);
  ASSERT_TRUE(scaler) << error;
  {
    FrameLease input = source.acquire(1'000'000'000LL);
    fill_constant(input, 10, 20, 30);
    FrameLease output;
    ASSERT_TRUE(scaler->scale(input, 32, 24, output, error)) << error;
    check_constant(output, 32, 24, 10, 20, 30);
    // Geometry cannot change while an output lease from the old pool lives.
    FrameLease second;
    EXPECT_FALSE(scaler->scale(input, 16, 16, second, error));
    EXPECT_FALSE(error.empty());
  }
  FrameLease input = source.acquire(2'000'000'000LL);
  fill_constant(input, 40, 60, 80);
  FrameLease output;
  ASSERT_TRUE(scaler->scale(input, 16, 16, output, error)) << error;
  check_constant(output, 16, 16, 40, 60, 80);
}

TEST(VideoScalerTest, SoftwareScalerUpscalesAndDownscales)
{
  const uint32_t src_w = 8;
  const uint32_t src_h = 6;
  const uint32_t src_stride = 8;
  const uint32_t src_aligned = 8;
  std::vector<uint8_t> source(src_stride * src_aligned * 3 / 2, 0);
  for (uint32_t y = 0; y < src_h; ++y) {
    for (uint32_t x = 0; x < src_w; ++x) {
      source[y * src_stride + x] = static_cast<uint8_t>(x * 16 + y);
    }
  }
  for (uint32_t y = 0; y < src_h / 2; ++y) {
    for (uint32_t x = 0; x < src_w / 2; ++x) {
      source[src_stride * src_aligned + y * src_stride + x * 2] = 128;
      source[src_stride * src_aligned + y * src_stride + x * 2 + 1] = 64;
    }
  }
  const uint32_t dst_w = 16;
  const uint32_t dst_h = 12;
  const uint32_t dst_stride = 16;
  std::vector<uint8_t> destination(dst_stride * 16 * 3 / 2, 0);
  scale_nv12_software(
    source.data(), src_w, src_h, src_stride, src_aligned,
    destination.data(), dst_w, dst_h, dst_stride, 16);
  // Corner pixels are copied exactly by the bilinear mapping.
  EXPECT_EQ(destination[0], source[0]);
  EXPECT_EQ(destination[dst_w - 1], source[src_w - 1]);
  EXPECT_EQ(
    destination[(dst_h - 1) * dst_stride + dst_w - 1],
    source[(src_h - 1) * src_stride + src_w - 1]);
  EXPECT_EQ(destination[dst_stride * 16], 128);
  EXPECT_EQ(destination[dst_stride * 16 + 1], 64);
}

#if ROBOT_WEBRTC_HAVE_RGA
TEST(VideoScalerTest, RgaScalerScalesConstantFrame)
{
  robot_webrtc::av::DmaHeapBuffer source_buffer;
  std::string error;
  const size_t source_bytes =
    static_cast<size_t>(64) * 48 + static_cast<size_t>(64) * 24;
  ASSERT_TRUE(
    source_buffer.allocate("/dev/dma_heap/cma", source_bytes, error))
    << error;
  robot_webrtc::av::FramePool source_pool(1, "rga-source", 5'000'000'000LL);
  source_pool.set_buffer(
    0, source_buffer.fd(), source_buffer.data(), source_buffer.length());
  robot_webrtc::av::CaptureMetaParams params;
  params.frame_id = 1;
  params.sequence = 1;
  params.capture_ts_mono_ns = 3'000'000'000LL;
  params.width = 64;
  params.height = 48;
  params.stride = 64;
  params.aligned_height = 48;
  params.buffer_bytes = source_bytes;
  params.uv_offset = static_cast<size_t>(64) * 48;
  const robot_webrtc::av::FrameMeta meta =
    robot_webrtc::av::make_capture_meta(params);
  FrameLease input = source_pool.acquire(
    meta, "test", 3'000'000'000LL,
    robot_webrtc::av::FramePriority::kHigh);
  ASSERT_TRUE(input.valid());
  fill_constant(input, 77, 44, 188);
  VideoScalerConfig config;
  config.prefer_hardware = true;
  config.dma_heap = "/dev/dma_heap/cma-uncached";
  auto scaler = make_nv12_video_scaler(config, error);
  ASSERT_TRUE(scaler) << error;
  FrameLease output;
  ASSERT_TRUE(scaler->scale(input, 48, 36, output, error)) << error;
  EXPECT_STREQ(scaler->name(), "rga");
  check_constant(output, 48, 36, 77, 44, 188);
}
#endif
}  // namespace
