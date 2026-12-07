// convert.cpp — V4L2 原始帧 -> rgb8
//
// UVC 与 MIPI 相机的常见像素格式统一在这里转换，节点侧不关心来源。
#include "robot_camera/convert.hpp"

#include <linux/videodev2.h>

#include <cstring>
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

/// BT.601 limited-range YUV -> RGB（定点，无浮点）。
inline void yuvToRgb(int y, int u, int v, uint8_t * out)
{
  const int c = y - 16;
  const int d = u - 128;
  const int e = v - 128;
  out[0] = clamp8((298 * c + 409 * e + 128) >> 8);
  out[1] = clamp8((298 * c - 100 * d - 208 * e + 128) >> 8);
  out[2] = clamp8((298 * c + 516 * d + 128) >> 8);
}

/// YUYV/UYVY: 每 2 像素 4 字节。yuyv_order=true 表示 Y0 U Y1 V。
void yuv422PackedToRgb8(
  const uint8_t * src, size_t src_size, uint32_t width, uint32_t height,
  uint32_t bytes_per_line, bool yuyv_order, std::vector<uint8_t> & dst)
{
  const uint32_t line_stride = bytes_per_line ? bytes_per_line : width * 2;
  dst.resize(static_cast<size_t>(width) * height * 3);

  for (uint32_t y = 0; y < height; ++y) {
    if (static_cast<size_t>(y + 1) * line_stride > src_size) break;
    const uint8_t * line = src + static_cast<size_t>(y) * line_stride;
    uint8_t * out = dst.data() + static_cast<size_t>(y) * width * 3;

    for (uint32_t x = 0; x + 1 < width; x += 2) {
      const uint8_t b0 = line[x * 2 + 0];
      const uint8_t b1 = line[x * 2 + 1];
      const uint8_t b2 = line[x * 2 + 2];
      const uint8_t b3 = line[x * 2 + 3];

      const int y0 = yuyv_order ? b0 : b1;
      const int u = yuyv_order ? b1 : b0;
      const int y1 = yuyv_order ? b2 : b3;
      const int v = yuyv_order ? b3 : b2;

      yuvToRgb(y0, u, v, out + x * 3);
      yuvToRgb(y1, u, v, out + x * 3 + 3);
    }

    // 奇数宽度：最后一列用同组色度补一个像素。
    if (width & 1u) {
      const uint32_t x = width - 1;
      const size_t si = (x / 2) * 4;
      if (si + 3 < line_stride) {
        const int yy = yuyv_order ? line[si] : line[si + 1];
        const int u = yuyv_order ? line[si + 1] : line[si];
        const int v = yuyv_order ? line[si + 3] : line[si + 2];
        yuvToRgb(yy, u, v, out + x * 3);
      }
    }
  }
}

/// NV12/NV21: Y 平面 + 交错 UV 平面（半尺寸）。
/// uv_order_first=true 表示 V 在前（NV21），false 表示 U 在前（NV12）。
void nv12ToRgb8(
  const uint8_t * src, size_t src_size, uint32_t width, uint32_t height,
  uint32_t bytes_per_line, bool uv_order_first, std::vector<uint8_t> & dst)
{
  const uint32_t y_stride = bytes_per_line ? bytes_per_line : width;
  const uint32_t uv_stride = y_stride;  // UV 行宽通常与 Y 行宽相同
  const size_t y_size = static_cast<size_t>(y_stride) * height;
  const size_t uv_size = static_cast<size_t>(uv_stride) * ((height + 1) / 2);

  dst.resize(static_cast<size_t>(width) * height * 3);
  if (src_size < y_size + uv_size) {
    // 数据不足时按可用部分转换，避免整帧丢弃。
    if (src_size < y_size) return;
  }

  const uint8_t * y_plane = src;
  const uint8_t * uv_plane = src + y_size;

  for (uint32_t y = 0; y < height; ++y) {
    const uint8_t * yrow = y_plane + static_cast<size_t>(y) * y_stride;
    const uint8_t * uvrow = uv_plane + static_cast<size_t>(y / 2) * uv_stride;
    uint8_t * out = dst.data() + static_cast<size_t>(y) * width * 3;

    for (uint32_t x = 0; x < width; ++x) {
      const int yy = yrow[x];
      const size_t uvi = static_cast<size_t>(x / 2) * 2;
      const int c0 = uvrow[uvi];
      const int c1 = uvrow[uvi + 1];
      const int u = uv_order_first ? c1 : c0;
      const int v = uv_order_first ? c0 : c1;
      yuvToRgb(yy, u, v, out + static_cast<size_t>(x) * 3);
    }
  }
}

/// I420/YV12: Y 平面 + U 平面 + V 平面（各为四分之一）。
/// v_first=true 表示 Y-V-U 顺序（YV12），false 表示 Y-U-V（I420）。
void yuv420PlanarToRgb8(
  const uint8_t * src, size_t src_size, uint32_t width, uint32_t height,
  uint32_t bytes_per_line, bool v_first, std::vector<uint8_t> & dst)
{
  const uint32_t y_stride = bytes_per_line ? bytes_per_line : width;
  const uint32_t c_stride = (y_stride + 1) / 2;
  const uint32_t c_height = (height + 1) / 2;
  const size_t y_size = static_cast<size_t>(y_stride) * height;
  const size_t c_size = static_cast<size_t>(c_stride) * c_height;

  dst.resize(static_cast<size_t>(width) * height * 3);
  if (src_size < y_size) return;

  const uint8_t * y_plane = src;
  const uint8_t * u_plane = src + y_size;
  const uint8_t * v_plane = u_plane + c_size;
  if (src_size < y_size + 2 * c_size) {
    // 色度不完整时退化成灰度，仍输出可用图像。
    v_plane = nullptr;
  }
  if (v_first) std::swap(u_plane, v_plane);

  for (uint32_t y = 0; y < height; ++y) {
    const uint8_t * yrow = y_plane + static_cast<size_t>(y) * y_stride;
    const uint8_t * urow = u_plane + static_cast<size_t>(y / 2) * c_stride;
    const uint8_t * vrow = v_plane ? v_plane + static_cast<size_t>(y / 2) * c_stride
      : nullptr;
    uint8_t * out = dst.data() + static_cast<size_t>(y) * width * 3;

    for (uint32_t x = 0; x < width; ++x) {
      const int yy = yrow[x];
      if (vrow == nullptr) {
        out[x * 3 + 0] = out[x * 3 + 1] = out[x * 3 + 2] = static_cast<uint8_t>(yy);
        continue;
      }
      const int u = urow[x / 2];
      const int v = vrow[x / 2];
      yuvToRgb(yy, u, v, out + static_cast<size_t>(x) * 3);
    }
  }
}

/// NV16/NV61: Y 平面 + 交错 UV 平面（全尺寸，不是半尺寸）。
void nv16ToRgb8(
  const uint8_t * src, size_t src_size, uint32_t width, uint32_t height,
  uint32_t bytes_per_line, bool uv_order_first, std::vector<uint8_t> & dst)
{
  const uint32_t y_stride = bytes_per_line ? bytes_per_line : width;
  const size_t y_size = static_cast<size_t>(y_stride) * height;

  dst.resize(static_cast<size_t>(width) * height * 3);
  if (src_size < y_size) return;

  const uint8_t * y_plane = src;
  const uint8_t * uv_plane = src + y_size;

  for (uint32_t y = 0; y < height; ++y) {
    const uint8_t * yrow = y_plane + static_cast<size_t>(y) * y_stride;
    const uint8_t * uvrow = uv_plane + static_cast<size_t>(y) * y_stride;
    uint8_t * out = dst.data() + static_cast<size_t>(y) * width * 3;

    for (uint32_t x = 0; x < width; ++x) {
      const int yy = yrow[x];
      const size_t uvi = static_cast<size_t>(x / 2) * 2;
      const int c0 = uvrow[uvi];
      const int c1 = uvrow[uvi + 1];
      const int u = uv_order_first ? c1 : c0;
      const int v = uv_order_first ? c0 : c1;
      yuvToRgb(yy, u, v, out + static_cast<size_t>(x) * 3);
    }
  }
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
  uint32_t & out_width, uint32_t & out_height)
{
  jpeg_decompress_struct cinfo{};
  JpegErrorMgr jerr{};
  cinfo.err = jpeg_std_error(&jerr.pub);
  jerr.pub.error_exit = onJpegError;

  if (setjmp(jerr.jump)) {
    jpeg_destroy_decompress(&cinfo);
    return false;
  }

  jpeg_create_decompress(&cinfo);
  jpeg_mem_src(&cinfo, const_cast<unsigned char *>(src), src_size);
  jpeg_read_header(&cinfo, TRUE);
  cinfo.out_color_space = JCS_RGB;
  jpeg_start_decompress(&cinfo);

  out_width = cinfo.output_width;
  out_height = cinfo.output_height;
  dst.resize(static_cast<size_t>(out_width) * out_height * 3);

  const size_t row_stride = static_cast<size_t>(out_width) * 3;
  while (cinfo.output_scanline < cinfo.output_height) {
    uint8_t * row = dst.data() + cinfo.output_scanline * row_stride;
    jpeg_read_scanlines(&cinfo, &row, 1);
  }

  jpeg_finish_decompress(&cinfo);
  jpeg_destroy_decompress(&cinfo);
  return true;
}

#endif  // ROBOT_CAMERA_WITH_JPEG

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
#ifdef V4L2_PIX_FMT_YUV420
    case V4L2_PIX_FMT_YUV420:
#endif
#ifdef V4L2_PIX_FMT_YVU420
    case V4L2_PIX_FMT_YVU420:
#endif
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

  if (src == nullptr || src_size == 0) {
    error = "空帧";
    return false;
  }

  switch (pixel_format) {
    case V4L2_PIX_FMT_YUYV:
      yuv422PackedToRgb8(src, src_size, width, height, bytes_per_line, true, dst);
      error.clear();
      return true;

    case V4L2_PIX_FMT_UYVY:
      yuv422PackedToRgb8(src, src_size, width, height, bytes_per_line, false, dst);
      error.clear();
      return true;

    case V4L2_PIX_FMT_NV12:
      nv12ToRgb8(src, src_size, width, height, bytes_per_line, false, dst);
      error.clear();
      return true;

    case V4L2_PIX_FMT_NV21:
      nv12ToRgb8(src, src_size, width, height, bytes_per_line, true, dst);
      error.clear();
      return true;

    case V4L2_PIX_FMT_NV16:
      nv16ToRgb8(src, src_size, width, height, bytes_per_line, false, dst);
      error.clear();
      return true;

    case V4L2_PIX_FMT_NV61:
      nv16ToRgb8(src, src_size, width, height, bytes_per_line, true, dst);
      error.clear();
      return true;

#ifdef V4L2_PIX_FMT_YUV420
    case V4L2_PIX_FMT_YUV420:
      yuv420PlanarToRgb8(src, src_size, width, height, bytes_per_line, false, dst);
      error.clear();
      return true;
#endif

#ifdef V4L2_PIX_FMT_YVU420
    case V4L2_PIX_FMT_YVU420:
      yuv420PlanarToRgb8(src, src_size, width, height, bytes_per_line, true, dst);
      error.clear();
      return true;
#endif

    case V4L2_PIX_FMT_RGB24: {
      const size_t stride = bytes_per_line ? bytes_per_line : width * 3;
      dst.resize(static_cast<size_t>(width) * height * 3);
      for (uint32_t y = 0; y < height; ++y) {
        if (static_cast<size_t>(y + 1) * stride > src_size) break;
        std::memcpy(
          dst.data() + static_cast<size_t>(y) * width * 3,
          src + static_cast<size_t>(y) * stride, static_cast<size_t>(width) * 3);
      }
      error.clear();
      return true;
    }

    case V4L2_PIX_FMT_BGR24: {
      const size_t stride = bytes_per_line ? bytes_per_line : width * 3;
      dst.resize(static_cast<size_t>(width) * height * 3);
      for (uint32_t y = 0; y < height; ++y) {
        if (static_cast<size_t>(y + 1) * stride > src_size) break;
        const uint8_t * line = src + static_cast<size_t>(y) * stride;
        uint8_t * out = dst.data() + static_cast<size_t>(y) * width * 3;
        for (uint32_t x = 0; x < width; ++x) {
          out[x * 3 + 0] = line[x * 3 + 2];
          out[x * 3 + 1] = line[x * 3 + 1];
          out[x * 3 + 2] = line[x * 3 + 0];
        }
      }
      error.clear();
      return true;
    }

    case V4L2_PIX_FMT_GREY: {
      const size_t stride = bytes_per_line ? bytes_per_line : width;
      dst.resize(static_cast<size_t>(width) * height * 3);
      for (uint32_t y = 0; y < height; ++y) {
        if (static_cast<size_t>(y + 1) * stride > src_size) break;
        const uint8_t * line = src + static_cast<size_t>(y) * stride;
        uint8_t * out = dst.data() + static_cast<size_t>(y) * width * 3;
        for (uint32_t x = 0; x < width; ++x) {
          out[x * 3 + 0] = out[x * 3 + 1] = out[x * 3 + 2] = line[x];
        }
      }
      error.clear();
      return true;
    }

    case V4L2_PIX_FMT_MJPEG:
    case V4L2_PIX_FMT_JPEG:
#ifdef ROBOT_CAMERA_WITH_JPEG
      if (!decodeMjpeg(src, src_size, dst, out_width, out_height)) {
        error = "MJPG 解码失败（数据损坏或尺寸不受支持）";
        return false;
      }
      error.clear();
      return true;
#else
      error = "本节点编译时未启用 MJPG 支持，请改用 YUYV/NV12，或安装 libjpeg-dev 后重编";
      return false;
#endif

    default:
      error = "不支持的像素格式: " + std::to_string(pixel_format);
      return false;
  }
}

}  // namespace robot_camera
