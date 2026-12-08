// convert.cpp — V4L2 原始帧 -> rgb8
//
// 所有非压缩格式都要求完整帧。拒绝截断、非法 stride 和尺寸溢出，
// 不输出只转换了一部分或缺少色度平面的图像。
#include "robot_camera/convert.hpp"

#include <linux/videodev2.h>

#include <cstring>
#include <limits>
#include <new>
#include <stdexcept>
#include <string>
#include <utility>

#ifdef ROBOT_CAMERA_WITH_JPEG
#include <jpeglib.h>
#include <setjmp.h>
#endif

namespace robot_camera
{
namespace
{

inline uint8_t clamp8(int v)
{
  return static_cast<uint8_t>(v < 0 ? 0 : (v > 255 ? 255 : v));
}

inline void yuvToRgb(int y, int u, int v, uint8_t * out)
{
  const int c = y - 16;
  const int d = u - 128;
  const int e = v - 128;
  out[0] = clamp8((298 * c + 409 * e + 128) >> 8);
  out[1] = clamp8((298 * c - 100 * d - 208 * e + 128) >> 8);
  out[2] = clamp8((298 * c + 516 * d + 128) >> 8);
}

bool checkedAdd(size_t a, size_t b, size_t & out)
{
  if (a > std::numeric_limits<size_t>::max() - b) return false;
  out = a + b;
  return true;
}

bool checkedMul(size_t a, size_t b, size_t & out)
{
  if (a != 0 && b > std::numeric_limits<size_t>::max() / a) return false;
  out = a * b;
  return true;
}

bool outputSize(uint32_t width, uint32_t height, size_t & size)
{
  return checkedMul(static_cast<size_t>(width), height, size) &&
         checkedMul(size, 3, size);
}

bool planeSize(size_t stride, size_t rows, size_t & size)
{
  return checkedMul(stride, rows, size);
}

bool validatePacked(
  size_t src_size, size_t stride, size_t row_bytes, uint32_t height, std::string & error)
{
  if (stride < row_bytes) {
    error = "bytes_per_line 小于单行有效数据";
    return false;
  }
  size_t required = 0;
  if (!planeSize(stride, height, required)) {
    error = "帧尺寸乘法溢出";
    return false;
  }
  if (src_size < required) {
    error = "帧被截断: 需要 " + std::to_string(required) + " 字节，实际 " +
      std::to_string(src_size);
    return false;
  }
  return true;
}

void packed422ToRgb8(
  const uint8_t * src, uint32_t width, uint32_t height, size_t stride,
  bool yuyv_order, std::vector<uint8_t> & dst)
{
  for (uint32_t y = 0; y < height; ++y) {
    const uint8_t * line = src + static_cast<size_t>(y) * stride;
    uint8_t * out = dst.data() + static_cast<size_t>(y) * width * 3;
    for (uint32_t x = 0; x < width; x += 2) {
      const size_t si = static_cast<size_t>(x / 2) * 4;
      const uint8_t b0 = line[si];
      const uint8_t b1 = line[si + 1];
      const uint8_t b2 = line[si + 2];
      const uint8_t b3 = line[si + 3];
      const int y0 = yuyv_order ? b0 : b1;
      const int u = yuyv_order ? b1 : b0;
      const int y1 = yuyv_order ? b2 : b3;
      const int v = yuyv_order ? b3 : b2;
      yuvToRgb(y0, u, v, out + static_cast<size_t>(x) * 3);
      if (x + 1 < width) yuvToRgb(y1, u, v, out + static_cast<size_t>(x + 1) * 3);
    }
  }
}

bool semiPlanarToRgb8(
  const uint8_t * src, size_t src_size, uint32_t width, uint32_t height,
  uint32_t bytes_per_line, bool uv_order_first, bool vertically_subsampled,
  std::vector<uint8_t> & dst, std::string & error)
{
  size_t chroma_width = 0;
  if (!checkedAdd(width / 2, width % 2, chroma_width) ||
    !checkedMul(chroma_width, 2, chroma_width))
  {
    error = "色度行宽溢出";
    return false;
  }
  const size_t y_stride = bytes_per_line ? bytes_per_line : width;
  const size_t uv_stride = bytes_per_line ? bytes_per_line : chroma_width;
  if (y_stride < width || uv_stride < chroma_width) {
    error = "Y/UV 平面 stride 小于有效行宽";
    return false;
  }
  const size_t uv_height = vertically_subsampled ? (height / 2 + height % 2) : height;
  size_t y_size = 0;
  size_t uv_size = 0;
  size_t required = 0;
  if (!planeSize(y_stride, height, y_size) || !planeSize(uv_stride, uv_height, uv_size) ||
    !checkedAdd(y_size, uv_size, required))
  {
    error = "半平面帧尺寸乘法溢出";
    return false;
  }
  if (src_size < required) {
    error = "Y 或 UV 平面被截断: 需要 " + std::to_string(required) + " 字节，实际 " +
      std::to_string(src_size);
    return false;
  }

  const uint8_t * y_plane = src;
  const uint8_t * uv_plane = src + y_size;
  for (uint32_t y = 0; y < height; ++y) {
    const uint8_t * yrow = y_plane + static_cast<size_t>(y) * y_stride;
    const uint8_t * uvrow = uv_plane +
      static_cast<size_t>(vertically_subsampled ? y / 2 : y) * uv_stride;
    uint8_t * out = dst.data() + static_cast<size_t>(y) * width * 3;
    for (uint32_t x = 0; x < width; ++x) {
      const size_t uvi = static_cast<size_t>(x / 2) * 2;
      const int c0 = uvrow[uvi];
      const int c1 = uvrow[uvi + 1];
      yuvToRgb(
        yrow[x], uv_order_first ? c1 : c0, uv_order_first ? c0 : c1,
        out + static_cast<size_t>(x) * 3);
    }
  }
  return true;
}

bool planar420ToRgb8(
  const uint8_t * src, size_t src_size, uint32_t width, uint32_t height,
  uint32_t bytes_per_line, bool v_first, std::vector<uint8_t> & dst, std::string & error)
{
  const size_t y_stride = bytes_per_line ? bytes_per_line : width;
  const size_t c_width = width / 2 + width % 2;
  const size_t c_stride = bytes_per_line ? (y_stride / 2 + y_stride % 2) : c_width;
  const size_t c_height = height / 2 + height % 2;
  if (y_stride < width || c_stride < c_width) {
    error = "Y/U/V 平面 stride 小于有效行宽";
    return false;
  }
  size_t y_size = 0;
  size_t c_size = 0;
  size_t two_c_size = 0;
  size_t required = 0;
  if (!planeSize(y_stride, height, y_size) || !planeSize(c_stride, c_height, c_size) ||
    !checkedAdd(c_size, c_size, two_c_size) || !checkedAdd(y_size, two_c_size, required))
  {
    error = "I420/YV12 帧尺寸乘法溢出";
    return false;
  }
  if (src_size < required) {
    error = "Y、U 或 V 平面被截断: 需要 " + std::to_string(required) + " 字节，实际 " +
      std::to_string(src_size);
    return false;
  }

  const uint8_t * y_plane = src;
  const uint8_t * first_plane = src + y_size;
  const uint8_t * second_plane = first_plane + c_size;
  const uint8_t * u_plane = v_first ? second_plane : first_plane;
  const uint8_t * v_plane = v_first ? first_plane : second_plane;
  for (uint32_t y = 0; y < height; ++y) {
    const size_t cy = y / 2;
    const uint8_t * yrow = y_plane + static_cast<size_t>(y) * y_stride;
    const uint8_t * urow = u_plane + cy * c_stride;
    const uint8_t * vrow = v_plane + cy * c_stride;
    uint8_t * out = dst.data() + static_cast<size_t>(y) * width * 3;
    for (uint32_t x = 0; x < width; ++x) {
      yuvToRgb(yrow[x], urow[x / 2], vrow[x / 2], out + static_cast<size_t>(x) * 3);
    }
  }
  return true;
}

#ifdef ROBOT_CAMERA_WITH_JPEG
struct JpegErrorMgr
{
  jpeg_error_mgr pub;
  jmp_buf jump;
};

void onJpegError(j_common_ptr cinfo)
{
  auto * mgr = reinterpret_cast<JpegErrorMgr *>(cinfo->err);
  longjmp(mgr->jump, 1);
}

bool decodeMjpeg(
  const uint8_t * src, size_t src_size, std::vector<uint8_t> & dst,
  uint32_t & out_width, uint32_t & out_height, std::string & error)
{
  jpeg_decompress_struct cinfo{};
  JpegErrorMgr jerr{};
  cinfo.err = jpeg_std_error(&jerr.pub);
  jerr.pub.error_exit = onJpegError;
  if (setjmp(jerr.jump)) {
    jpeg_destroy_decompress(&cinfo);
    error = "MJPG 解码失败（数据损坏、不完整或尺寸溢出）";
    return false;
  }

  jpeg_create_decompress(&cinfo);
  jpeg_mem_src(&cinfo, const_cast<unsigned char *>(src), src_size);
  jpeg_read_header(&cinfo, TRUE);
  cinfo.out_color_space = JCS_RGB;
  jpeg_start_decompress(&cinfo);
  out_width = cinfo.output_width;
  out_height = cinfo.output_height;
  size_t decoded_size = 0;
  size_t row_stride = 0;
  if (cinfo.output_components != 3 || out_width == 0 || out_height == 0 ||
    !outputSize(out_width, out_height, decoded_size) ||
    !checkedMul(out_width, 3, row_stride))
  {
    jpeg_destroy_decompress(&cinfo);
    error = "MJPG 输出尺寸非法或溢出";
    return false;
  }
  dst.resize(decoded_size);
  while (cinfo.output_scanline < cinfo.output_height) {
    uint8_t * row = dst.data() + cinfo.output_scanline * row_stride;
    if (jpeg_read_scanlines(&cinfo, &row, 1) != 1) {
      jpeg_destroy_decompress(&cinfo);
      error = "MJPG 扫描行不完整";
      return false;
    }
  }
  jpeg_finish_decompress(&cinfo);
  jpeg_destroy_decompress(&cinfo);
  return true;
}
#endif

}  // namespace

bool hasMjpegSupport()
{
#ifdef ROBOT_CAMERA_WITH_JPEG
  return true;
#else
  return false;
#endif
}

bool isFormatSupported(uint32_t pixel_format)
{
  switch (pixel_format) {
    case V4L2_PIX_FMT_YUYV:
    case V4L2_PIX_FMT_UYVY:
    case V4L2_PIX_FMT_RGB24:
    case V4L2_PIX_FMT_BGR24:
    case V4L2_PIX_FMT_GREY:
    case V4L2_PIX_FMT_NV12:
    case V4L2_PIX_FMT_NV21:
    case V4L2_PIX_FMT_NV16:
    case V4L2_PIX_FMT_NV61:
    case V4L2_PIX_FMT_YUV420:
    case V4L2_PIX_FMT_YVU420:
      return true;
    case V4L2_PIX_FMT_MJPEG:
    case V4L2_PIX_FMT_JPEG:
      return hasMjpegSupport();
    default:
      return false;
  }
}

bool convertToRgb8(
  uint32_t pixel_format, const uint8_t * src, size_t src_size,
  uint32_t width, uint32_t height, uint32_t bytes_per_line,
  std::vector<uint8_t> & dst, uint32_t & out_width, uint32_t & out_height,
  std::string & error)
{
  out_width = width;
  out_height = height;
  dst.clear();
  if (src == nullptr || src_size == 0) {
    error = "空帧";
    return false;
  }
  if (width == 0 || height == 0) {
    error = "图像宽高必须大于零";
    return false;
  }

  try {
    if (pixel_format == V4L2_PIX_FMT_MJPEG || pixel_format == V4L2_PIX_FMT_JPEG) {
#ifdef ROBOT_CAMERA_WITH_JPEG
      if (!decodeMjpeg(src, src_size, dst, out_width, out_height, error)) {
        dst.clear();
        return false;
      }
      error.clear();
      return true;
#else
      error = "本节点编译时未启用 MJPG 支持，请安装 libjpeg-dev 后重编";
      return false;
#endif
    }

    size_t rgb_size = 0;
    if (!outputSize(width, height, rgb_size)) {
      error = "RGB 输出尺寸乘法溢出";
      return false;
    }

    if (pixel_format == V4L2_PIX_FMT_NV12 || pixel_format == V4L2_PIX_FMT_NV21 ||
      pixel_format == V4L2_PIX_FMT_NV16 || pixel_format == V4L2_PIX_FMT_NV61)
    {
      // 先验证完整平面，再分配输出，失败时不会留下半张图。
      std::vector<uint8_t> probe;
      (void)probe;
      size_t y_size = 0;
      size_t uv_size = 0;
      size_t required = 0;
      const size_t uv_width = static_cast<size_t>(width / 2 + width % 2) * 2;
      const size_t y_stride = bytes_per_line ? bytes_per_line : width;
      const size_t uv_stride = bytes_per_line ? bytes_per_line : uv_width;
      const size_t uv_height = (pixel_format == V4L2_PIX_FMT_NV12 ||
        pixel_format == V4L2_PIX_FMT_NV21) ? height / 2 + height % 2 : height;
      if (y_stride < width || uv_stride < uv_width ||
        !planeSize(y_stride, height, y_size) || !planeSize(uv_stride, uv_height, uv_size) ||
        !checkedAdd(y_size, uv_size, required))
      {
        error = "NV12/NV16 非法 stride 或尺寸溢出";
        return false;
      }
      if (src_size < required) {
        error = "NV12/NV16 帧或 UV 平面被截断";
        return false;
      }
      dst.resize(rgb_size);
      return semiPlanarToRgb8(
        src, src_size, width, height, bytes_per_line,
        pixel_format == V4L2_PIX_FMT_NV21 || pixel_format == V4L2_PIX_FMT_NV61,
        pixel_format == V4L2_PIX_FMT_NV12 || pixel_format == V4L2_PIX_FMT_NV21,
        dst, error);
    }

    if (pixel_format == V4L2_PIX_FMT_YUV420 || pixel_format == V4L2_PIX_FMT_YVU420) {
      // planar420ToRgb8 做完整平面检查；分配在检查之后由同一函数前的预检保证。
      const size_t y_stride = bytes_per_line ? bytes_per_line : width;
      const size_t c_stride = bytes_per_line ? y_stride / 2 + y_stride % 2 :
        width / 2 + width % 2;
      size_t y_size = 0;
      size_t c_size = 0;
      size_t required = 0;
      if (y_stride < width || c_stride < width / 2 + width % 2 ||
        !planeSize(y_stride, height, y_size) ||
        !planeSize(c_stride, height / 2 + height % 2, c_size) ||
        !checkedAdd(y_size, c_size, required) || !checkedAdd(required, c_size, required))
      {
        error = "I420/YV12 非法 stride 或尺寸溢出";
        return false;
      }
      if (src_size < required) {
        error = "I420/YV12 的 Y/U/V 平面不完整";
        return false;
      }
      dst.resize(rgb_size);
      return planar420ToRgb8(
        src, src_size, width, height, bytes_per_line,
        pixel_format == V4L2_PIX_FMT_YVU420, dst, error);
    }

    size_t row_bytes = 0;
    size_t default_stride = 0;
    if (pixel_format == V4L2_PIX_FMT_YUYV || pixel_format == V4L2_PIX_FMT_UYVY) {
      if (!checkedAdd(width / 2, width % 2, row_bytes) || !checkedMul(row_bytes, 4, row_bytes)) {
        error = "YUYV/UYVY 行宽溢出";
        return false;
      }
      default_stride = row_bytes;
    } else if (pixel_format == V4L2_PIX_FMT_RGB24 || pixel_format == V4L2_PIX_FMT_BGR24) {
      if (!checkedMul(width, 3, row_bytes)) {
        error = "RGB/BGR 行宽溢出";
        return false;
      }
      default_stride = row_bytes;
    } else if (pixel_format == V4L2_PIX_FMT_GREY) {
      row_bytes = width;
      default_stride = width;
    } else {
      error = "不支持的像素格式: " + std::to_string(pixel_format);
      return false;
    }

    const size_t stride = bytes_per_line ? bytes_per_line : default_stride;
    if (!validatePacked(src_size, stride, row_bytes, height, error)) return false;
    dst.resize(rgb_size);

    if (pixel_format == V4L2_PIX_FMT_YUYV || pixel_format == V4L2_PIX_FMT_UYVY) {
      packed422ToRgb8(src, width, height, stride, pixel_format == V4L2_PIX_FMT_YUYV, dst);
    } else {
      for (uint32_t y = 0; y < height; ++y) {
        const uint8_t * line = src + static_cast<size_t>(y) * stride;
        uint8_t * out = dst.data() + static_cast<size_t>(y) * width * 3;
        if (pixel_format == V4L2_PIX_FMT_RGB24) {
          std::memcpy(out, line, row_bytes);
        } else if (pixel_format == V4L2_PIX_FMT_BGR24) {
          for (uint32_t x = 0; x < width; ++x) {
            out[static_cast<size_t>(x) * 3] = line[static_cast<size_t>(x) * 3 + 2];
            out[static_cast<size_t>(x) * 3 + 1] = line[static_cast<size_t>(x) * 3 + 1];
            out[static_cast<size_t>(x) * 3 + 2] = line[static_cast<size_t>(x) * 3];
          }
        } else {
          for (uint32_t x = 0; x < width; ++x) {
            out[static_cast<size_t>(x) * 3] = line[x];
            out[static_cast<size_t>(x) * 3 + 1] = line[x];
            out[static_cast<size_t>(x) * 3 + 2] = line[x];
          }
        }
      }
    }
    error.clear();
    return true;
  } catch (const std::bad_alloc &) {
    dst.clear();
    error = "图像内存分配失败";
    return false;
  } catch (const std::length_error &) {
    dst.clear();
    error = "图像尺寸超过容器限制";
    return false;
  }
}

}  // namespace robot_camera
