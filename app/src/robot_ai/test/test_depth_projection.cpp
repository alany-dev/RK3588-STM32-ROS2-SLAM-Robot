#include <algorithm>
#include <array>
#include <cstdint>
#include <vector>

#include <gtest/gtest.h>

#include "robot_ai/depth_projection.hpp"

namespace {

robot_ai::DepthImageView view_of(const std::vector<uint8_t>& bytes, uint32_t width,
                                uint32_t height, uint32_t step,
                                const std::string& encoding = "16UC1") {
  return {width, height, step, encoding, false, bytes.data(), bytes.size()};
}

TEST(DepthProjection, UsesRowStepAndRejectsTruncatedData) {
  const std::vector<uint8_t> bytes{
    0xE8, 0x03, 0x00, 0x00, 0x00, 0x00,
    0xD0, 0x07, 0xB8, 0x0B, 0x00, 0x00};
  auto image = view_of(bytes, 2, 2, 6);
  float depth = 0.0f;
  ASSERT_TRUE(robot_ai::read_depth_meters(image, 0, 1, &depth));
  EXPECT_FLOAT_EQ(depth, 2.0f);
  ASSERT_TRUE(robot_ai::read_depth_meters(image, 1, 1, &depth));
  EXPECT_FLOAT_EQ(depth, 3.0f);

  image.data_size = 11;
  EXPECT_FALSE(robot_ai::valid_depth_layout(image));
}

TEST(DepthProjection, RejectsUnsupportedEncodingAndInvalidDepth) {
  const std::vector<uint8_t> bytes{0, 0, 0x10, 0x27};
  auto image = view_of(bytes, 2, 1, 4, "32FC1");
  float depth = 0.0f;
  EXPECT_FALSE(robot_ai::valid_depth_layout(image));
  image.encoding = "16UC1";
  EXPECT_TRUE(robot_ai::valid_depth_layout(image));
  EXPECT_FALSE(robot_ai::read_depth_meters(image, 0, 0, &depth));
  EXPECT_FALSE(robot_ai::read_depth_meters(image, 1, 0, &depth));
}

TEST(DepthProjection, RequiresValidSamplesAndReturnsMedian) {
  std::vector<uint8_t> bytes(5 * 5 * 2, 0);
  const uint16_t values[5] = {900, 1000, 1100, 1200, 1300};
  for (size_t i = 0; i < 5; ++i) {
    bytes[(12 + i) * 2] = static_cast<uint8_t>(values[i] & 0xff);
    bytes[(12 + i) * 2 + 1] = static_cast<uint8_t>(values[i] >> 8);
  }
  auto image = view_of(bytes, 5, 5, 10);
  float depth = 0.0f;
  ASSERT_TRUE(robot_ai::median_depth_in_window(image, 2, 2, &depth));
  EXPECT_FLOAT_EQ(depth, 1.1f);

  std::fill(bytes.begin(), bytes.end(), 0);
  EXPECT_FALSE(robot_ai::median_depth_in_window(image, 2, 2, &depth));
}

TEST(DepthProjection, RequiresRegisteredSynchronizedMatchingImageGeometry) {
  constexpr int64_t stamp = 1000000000;
  EXPECT_TRUE(robot_ai::synchronized_registered_depth(
    true, "camera", "camera", "camera", "camera",
    stamp, stamp + 10000000, stamp - 20000000, stamp + 30000000,
    640, 480, 640, 480, 640, 480, 0.05));
  EXPECT_FALSE(robot_ai::synchronized_registered_depth(
    false, "camera", "camera", "camera", "camera",
    stamp, stamp, stamp, stamp, 640, 480, 640, 480, 640, 480, 0.05));
  EXPECT_FALSE(robot_ai::synchronized_registered_depth(
    true, "camera", "camera", "depth_optical", "camera",
    stamp, stamp, stamp, stamp, 640, 480, 640, 480, 640, 480, 0.05));
  EXPECT_FALSE(robot_ai::synchronized_registered_depth(
    true, "camera", "camera", "camera", "camera",
    stamp, stamp, stamp, stamp, 640, 480, 320, 240, 320, 240, 0.05));
  EXPECT_FALSE(robot_ai::synchronized_registered_depth(
    true, "camera", "camera", "camera", "camera",
    stamp, stamp + 51000000, stamp, stamp, 640, 480, 640, 480, 640, 480, 0.05));
  EXPECT_FALSE(robot_ai::synchronized_registered_depth(
    true, "camera", "camera", "camera", "camera",
    stamp, 0, stamp, stamp, 640, 480, 640, 480, 640, 480, 0.05));
}

TEST(DepthProjection, ProjectsWithCameraInfoAndPreservesFrameCoordinates) {
  const std::array<double, 9> k{500, 0, 320, 0, 500, 240, 0, 0, 1};
  robot_ai::Point3f point{};
  ASSERT_TRUE(robot_ai::project_pixel(420, 340, 2.0f, k, {}, "plumb_bob", &point));
  EXPECT_NEAR(point.x, 0.4f, 1e-5f);
  EXPECT_NEAR(point.y, 0.4f, 1e-5f);
  EXPECT_FLOAT_EQ(point.z, 2.0f);
  EXPECT_FALSE(robot_ai::project_pixel(420, 340, 0.0f, k, {}, "plumb_bob", &point));
  EXPECT_FALSE(robot_ai::project_pixel(420, 340, 2.0f, k, {}, "unknown", &point));
}

}  // namespace
