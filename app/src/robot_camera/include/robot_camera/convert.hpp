// convert.hpp — V4L2 原始帧 -> rgb8
//
// 覆盖两类相机的常见输出：
//   UVC (USB 免驱)  : YUYV / UYVY / MJPG / RGB24 / BGR24
//   MIPI (CSI-2)    : NV12 / NV21 / NV16 / NV61 / YUV420(I420) / YV12
//
// MJPG 需要编译期找到 libjpeg，其余格式均为纯 C++ 实现。
#ifndef ROBOT_CAMERA__CONVERT_HPP_
#define ROBOT_CAMERA__CONVERT_HPP_

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace robot_camera
{

/// 把一帧 V4L2 原始数据转成 tightly packed rgb8。
/// out_width / out_height 返回实际输出尺寸（MJPG 解码尺寸可能不同于请求值）。
bool convertToRgb8(
  uint32_t pixel_format, const uint8_t * src, size_t src_size,
  uint32_t width, uint32_t height, uint32_t bytes_per_line,
  std::vector<uint8_t> & dst, uint32_t & out_width, uint32_t & out_height,
  std::string & error);

/// 该格式是否能被本模块转换（用于启动时提前报错）。
bool isFormatSupported(uint32_t pixel_format);

/// 编译期是否带 MJPG 解码能力。
bool hasMjpegSupport();

}  // namespace robot_camera

#endif  // ROBOT_CAMERA__CONVERT_HPP_
