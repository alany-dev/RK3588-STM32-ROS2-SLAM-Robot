#include "robot_camera/convert.hpp"

#include <linux/videodev2.h>

#include <cstdint>
#include <iostream>
#include <limits>
#include <string>
#include <vector>

namespace {

int failures = 0;

#define CHECK(condition) do { \
  if (!(condition)) { \
    std::cerr << "FAIL " << __FILE__ << ":" << __LINE__ << ": " #condition "\n"; \
    ++failures; \
  } \
} while (false)

struct Case {
  uint32_t format;
  size_t bytes;
  uint32_t stride;
};

bool convert(
    const Case& c, const std::vector<uint8_t>& src, std::vector<uint8_t>& dst,
    uint32_t width = 3, uint32_t height = 3) {
  uint32_t out_w = 0, out_h = 0;
  std::string error;
  return robot_camera::convertToRgb8(
      c.format, src.data(), src.size(), width, height, c.stride, dst, out_w, out_h, error);
}

void testCompleteAndTruncatedFrames() {
  const Case cases[] = {
      {V4L2_PIX_FMT_YUYV, 36, 12},
      {V4L2_PIX_FMT_UYVY, 36, 12},
      {V4L2_PIX_FMT_RGB24, 36, 12},
      {V4L2_PIX_FMT_BGR24, 36, 12},
      {V4L2_PIX_FMT_GREY, 18, 6},
      {V4L2_PIX_FMT_NV12, 30, 6},
      {V4L2_PIX_FMT_NV21, 30, 6},
      {V4L2_PIX_FMT_NV16, 36, 6},
      {V4L2_PIX_FMT_NV61, 36, 6},
      {V4L2_PIX_FMT_YUV420, 30, 6},
      {V4L2_PIX_FMT_YVU420, 30, 6},
  };
  for (const auto& c : cases) {
    std::vector<uint8_t> src(c.bytes);
    for (size_t i = 0; i < src.size(); ++i) src[i] = static_cast<uint8_t>(i * 13 + 7);
    std::vector<uint8_t> dst;
    CHECK(convert(c, src, dst));
    CHECK(dst.size() == 27);
    dst.assign(4, 0xee);
    src.pop_back();
    CHECK(!convert(c, src, dst));
    CHECK(dst.empty());
  }
}

void testYv12PlanesAndOddSizes() {
  // Y=128, V=255, U=128: YV12 必须是 Y-V-U，不能因降级路径解引用空 V 指针。
  Case yv12{V4L2_PIX_FMT_YVU420, 30, 6};
  std::vector<uint8_t> src(yv12.bytes, 128);
  std::fill(src.begin() + 18, src.begin() + 24, 255);
  std::vector<uint8_t> dst;
  CHECK(convert(yv12, src, dst));
  CHECK(dst.size() == 27);
  CHECK(dst[0] > dst[2]);

  // 奇数宽度的 packed 422 需要 ceil(width/2) 个四字节像素组。
  Case yuyv{V4L2_PIX_FMT_YUYV, 24, 12};
  src.assign(yuyv.bytes, 128);
  CHECK(convert(yuyv, src, dst, 3, 2));
  CHECK(dst.size() == 18);
}

void testInvalidStridesAndOverflow() {
  std::vector<uint8_t> dst{1, 2, 3};
  std::vector<uint8_t> src(128, 0);
  CHECK(!convert(Case{V4L2_PIX_FMT_RGB24, 36, 8}, src, dst));
  CHECK(!convert(Case{V4L2_PIX_FMT_YUYV, 36, 7}, src, dst));
  CHECK(!convert(Case{V4L2_PIX_FMT_NV12, 30, 3}, src, dst));  // UV 需要 4 字节
  CHECK(!convert(Case{V4L2_PIX_FMT_YUV420, 30, 4}, src, dst, 5, 3));
  CHECK(!convert(Case{V4L2_PIX_FMT_GREY, 30, 6}, src, dst, 0, 3));
  CHECK(!convert(Case{V4L2_PIX_FMT_GREY, 30, 6}, src, dst, 3, 0));

  uint32_t out_w = 0, out_h = 0;
  std::string error;
  const auto max = std::numeric_limits<uint32_t>::max();
  CHECK(!robot_camera::convertToRgb8(
      V4L2_PIX_FMT_RGB24, src.data(), src.size(), max, max, max,
      dst, out_w, out_h, error));
  CHECK(dst.empty());
  CHECK(!robot_camera::convertToRgb8(
      V4L2_PIX_FMT_NV12, nullptr, 0, 3, 3, 0, dst, out_w, out_h, error));
}

}  // namespace

int main() {
  testCompleteAndTruncatedFrames();
  testYv12PlanesAndOddSizes();
  testInvalidStridesAndOverflow();
  if (failures == 0) std::cout << "robot_camera conversion tests passed\n";
  return failures == 0 ? 0 : 1;
}
