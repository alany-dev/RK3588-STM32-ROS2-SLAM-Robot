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
#include "robot_webrtc/av/encode/video_scaler.hpp"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstring>
#include <mutex>
#include <utility>
#include <vector>

#include "robot_webrtc/av/frame/dma_buffer.hpp"
#include "robot_webrtc/features.hpp"

#if ROBOT_WEBRTC_HAVE_RGA
#include <rga/im2d.h>
#endif

namespace robot_webrtc::av
{
namespace
{
uint32_t clamp_u8(int64_t value)
{
  if (value < 0) {
    return 0;
  }
  if (value > 255) {
    return 255;
  }
  return static_cast<uint32_t>(value);
}

struct AxisMap
{
  std::vector<int> index0;
  std::vector<int> index1;
  std::vector<int64_t> weight;
};

AxisMap build_axis_map(uint32_t source, uint32_t target)
{
  AxisMap map;
  map.index0.resize(target);
  map.index1.resize(target);
  map.weight.resize(target);
  if (target == 0 || source == 0) {
    return map;
  }
  for (uint32_t i = 0; i < target; ++i) {
    const double position =
      (static_cast<double>(i) + 0.5) * static_cast<double>(source) /
      static_cast<double>(target) - 0.5;
    const double clamped = std::clamp(
      position, 0.0, static_cast<double>(source - 1));
    int i0 = static_cast<int>(std::floor(clamped));
    if (i0 >= static_cast<int>(source)) {
      i0 = static_cast<int>(source) - 1;
    }
    int i1 = std::min(i0 + 1, static_cast<int>(source) - 1);
    const double fraction = clamped - static_cast<double>(i0);
    map.index0[i] = i0;
    map.index1[i] = i1;
    map.weight[i] = static_cast<int64_t>(
      std::llround(fraction * 65536.0));
  }
  return map;
}
}  // namespace

uint32_t align16(uint32_t value)
{
  return (value + 15u) & ~15u;
}

void scale_nv12_software(
  const uint8_t * source, uint32_t source_width, uint32_t source_height,
  uint32_t source_stride, uint32_t source_aligned_height,
  uint8_t * destination, uint32_t target_width, uint32_t target_height,
  uint32_t target_stride, uint32_t target_aligned_height)
{
  if (source == nullptr || destination == nullptr || source_width == 0 ||
    source_height == 0 || target_width == 0 || target_height == 0)
  {
    return;
  }
  const uint32_t safe_source_stride =
    std::max(source_stride, source_width);
  const uint32_t safe_source_aligned =
    std::max(source_aligned_height, source_height);
  const uint32_t safe_target_stride = std::max(target_stride, target_width);
  const uint32_t safe_target_aligned =
    std::max(target_aligned_height, target_height);
  const size_t source_uv_offset =
    static_cast<size_t>(safe_source_stride) * safe_source_aligned;
  const size_t target_uv_offset =
    static_cast<size_t>(safe_target_stride) * safe_target_aligned;

  const AxisMap x_map = build_axis_map(source_width, target_width);
  const AxisMap y_map = build_axis_map(source_height, target_height);
  for (uint32_t ty = 0; ty < target_height; ++ty) {
    const int y0 = y_map.index0[ty];
    const int y1 = y_map.index1[ty];
    const int64_t wy = y_map.weight[ty];
    const uint8_t * row0 =
      source + static_cast<size_t>(y0) * safe_source_stride;
    const uint8_t * row1 =
      source + static_cast<size_t>(y1) * safe_source_stride;
    uint8_t * out =
      destination + static_cast<size_t>(ty) * safe_target_stride;
    for (uint32_t tx = 0; tx < target_width; ++tx) {
      const int x0 = x_map.index0[tx];
      const int x1 = x_map.index1[tx];
      const int64_t wx = x_map.weight[tx];
      const int64_t top =
        static_cast<int64_t>(row0[x0]) * (65536 - wx) +
        static_cast<int64_t>(row0[x1]) * wx;
      const int64_t bottom =
        static_cast<int64_t>(row1[x0]) * (65536 - wx) +
        static_cast<int64_t>(row1[x1]) * wx;
      const int64_t value =
        (top * (65536 - wy) + bottom * wy) >> 32;
      out[tx] = static_cast<uint8_t>(clamp_u8(value));
    }
  }

  const uint32_t source_uv_width = source_width / 2;
  const uint32_t source_uv_height = source_height / 2;
  const uint32_t target_uv_width = target_width / 2;
  const uint32_t target_uv_height = target_height / 2;
  if (source_uv_width == 0 || source_uv_height == 0 ||
    target_uv_width == 0 || target_uv_height == 0)
  {
    return;
  }
  for (uint32_t ty = 0; ty < target_uv_height; ++ty) {
    const uint32_t sy = std::min(
      source_uv_height - 1,
      static_cast<uint32_t>(
        (static_cast<uint64_t>(ty) * source_uv_height) /
        target_uv_height));
    const uint8_t * src_row = source + source_uv_offset +
      static_cast<size_t>(sy) * safe_source_stride;
    uint8_t * dst_row = destination + target_uv_offset +
      static_cast<size_t>(ty) * safe_target_stride;
    for (uint32_t tx = 0; tx < target_uv_width; ++tx) {
      const uint32_t sx = std::min(
        source_uv_width - 1,
        static_cast<uint32_t>(
          (static_cast<uint64_t>(tx) * source_uv_width) /
          target_uv_width));
      dst_row[tx * 2] = src_row[sx * 2];
      dst_row[tx * 2 + 1] = src_row[sx * 2 + 1];
    }
  }
}

namespace
{
class Nv12VideoScaler : public VideoScaler
{
public:
  explicit Nv12VideoScaler(VideoScalerConfig config)
  : config_(std::move(config))
  {
    if (!config_.now_fn) {
      config_.now_fn = common::monotonic_now_ns;
    }
    config_.output_buffers = std::max<size_t>(config_.output_buffers, 2);
#if ROBOT_WEBRTC_HAVE_RGA
    hardware_.store(config_.prefer_hardware);
#else
    hardware_.store(false);
#endif
  }

  const char * name() const override
  {
    return hardware_.load() ? "rga" : "software";
  }

  bool scale(
    const FrameLease & source, uint32_t width, uint32_t height,
    FrameLease & out, std::string & error) override
  {
    error.clear();
    if (!source.valid()) {
      error = "invalid source lease";
      return false;
    }
    const FrameMeta & source_meta = source.meta();
    if (source_meta.format != PixelFormat::NV12 ||
      source_meta.width == 0 || source_meta.height == 0)
    {
      error = "unsupported source frame";
      return false;
    }
    if ((width % 2) != 0 || (height % 2) != 0 || width < 16 ||
      height < 16 || width > 4096 || height > 4096)
    {
      error = "invalid target geometry";
      return false;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    if (!ensure_geometry_locked(width, height, error)) {
      return false;
    }
    if (!pool_) {
      error = "scaler output pool unavailable";
      return false;
    }
    FrameMeta target_meta = source_meta;
    target_meta.width = width;
    target_meta.height = height;
    target_meta.stride = stride_;
    target_meta.aligned_height = aligned_height_;
    target_meta.uv_offset = uv_offset_;
    target_meta.buffer_bytes = bytes_;
    target_meta.crop = CropRect{0, 0, width, height};
    target_meta.format = PixelFormat::NV12;
    FrameLease lease = pool_->acquire(
      target_meta, "scale", config_.now_fn(), FramePriority::kHigh);
    if (!lease.valid()) {
      error = "scaler output pool exhausted";
      return false;
    }
    Slot & slot = slots_.at(lease.slot());
    uint8_t * destination = slot_data(slot);
    bool scaled = false;
    if (hardware_.load()) {
      std::string rga_error;
      const int destination_fd = slot.dma.valid() ? slot.dma.fd() : -1;
      scaled = scale_rga_locked(
        source, destination_fd, destination, width, height, rga_error);
      if (!scaled) {
        hardware_.store(false);
      }
    }
    if (!scaled) {
      const uint32_t source_stride = source_meta.stride != 0 ?
        source_meta.stride : source_meta.width;
      const uint32_t source_aligned = source_meta.aligned_height != 0 ?
        source_meta.aligned_height : source_meta.height;
      const size_t source_uv_offset = source_meta.uv_offset != 0 ?
        source_meta.uv_offset :
        static_cast<size_t>(source_stride) * source_aligned;
      const auto * source_data =
        static_cast<const uint8_t *>(source.data());
      if (source_data == nullptr ||
        source_uv_offset + static_cast<size_t>(source_stride) *
        (source_aligned / 2) > source.capacity())
      {
        error = "source frame buffer is too small";
        return false;
      }
      scale_nv12_software(
        source_data, source_meta.width, source_meta.height, source_stride,
        source_aligned, destination, width, height, stride_, aligned_height_);
    }
    out = std::move(lease);
    return true;
  }

private:
  struct Slot
  {
    DmaHeapBuffer dma;
    std::vector<uint8_t> host;
  };

  uint8_t * slot_data(Slot & slot)
  {
    if (slot.dma.valid()) {
      return static_cast<uint8_t *>(slot.dma.data());
    }
    return slot.host.empty() ? nullptr : slot.host.data();
  }

  bool ensure_geometry_locked(
    uint32_t width, uint32_t height, std::string & error)
  {
    if (pool_ && width_ == width && height_ == height) {
      return true;
    }
    if (pool_ && pool_->free_slots() < pool_->capacity()) {
      error = "scaler output buffers still in use";
      return false;
    }
    pool_.reset();
    slots_.clear();
    const uint32_t stride = align16(width);
    const uint32_t aligned_height = align16(height);
    const size_t uv_offset = static_cast<size_t>(stride) * aligned_height;
    const size_t bytes = uv_offset * 3 / 2;
    const size_t count = config_.output_buffers;
    auto pool = std::make_unique<FramePool>(
      count, "scale", 5'000'000'000LL);
    std::vector<Slot> slots(count);
    bool hardware = hardware_.load();
    for (size_t i = 0; i < count; ++i) {
      int fd = -1;
      void * data = nullptr;
#if ROBOT_WEBRTC_HAVE_RGA
      if (hardware) {
        std::string allocate_error;
        if (slots[i].dma.allocate(config_.dma_heap, bytes, allocate_error)) {
          fd = slots[i].dma.fd();
          data = slots[i].dma.data();
        } else {
          hardware = false;
        }
      }
#else
      (void)bytes;
#endif
      if (data == nullptr) {
        slots[i].host.assign(bytes, 0);
        data = slots[i].host.data();
      }
      pool->set_buffer(
        static_cast<uint32_t>(i), fd, data, bytes);
    }
    if (!hardware) {
      hardware_.store(false);
    }
    pool_ = std::move(pool);
    slots_ = std::move(slots);
    width_ = width;
    height_ = height;
    stride_ = stride;
    aligned_height_ = aligned_height;
    uv_offset_ = uv_offset;
    bytes_ = bytes;
    return true;
  }

  bool scale_rga_locked(
    const FrameLease & source, int destination_fd, uint8_t * destination,
    uint32_t width, uint32_t height, std::string & error)
  {
#if ROBOT_WEBRTC_HAVE_RGA
    if (destination == nullptr && destination_fd < 0) {
      error = "scaler destination unavailable";
      return false;
    }
    const FrameMeta & meta = source.meta();
    if (meta.stride < meta.width ||
      meta.aligned_height < meta.height)
    {
      error = "invalid source stride";
      return false;
    }
    rga_buffer_t src{};
    if (source.dmabuf_fd() >= 0) {
      src = wrapbuffer_fd_t(
        source.dmabuf_fd(), static_cast<int>(meta.width),
        static_cast<int>(meta.height), static_cast<int>(meta.stride),
        static_cast<int>(meta.aligned_height), RK_FORMAT_YCbCr_420_SP);
    } else {
      if (source.data() == nullptr) {
        error = "source frame has no data";
        return false;
      }
      src = wrapbuffer_virtualaddr_t(
        const_cast<uint8_t *>(
          static_cast<const uint8_t *>(source.data())),
        static_cast<int>(meta.width), static_cast<int>(meta.height),
        static_cast<int>(meta.stride),
        static_cast<int>(meta.aligned_height), RK_FORMAT_YCbCr_420_SP);
    }
    rga_buffer_t dst{};
    if (destination_fd >= 0) {
      dst = wrapbuffer_fd_t(
        destination_fd, static_cast<int>(width), static_cast<int>(height),
        static_cast<int>(stride_), static_cast<int>(aligned_height_),
        RK_FORMAT_YCbCr_420_SP);
    } else {
      dst = wrapbuffer_virtualaddr_t(
        destination, static_cast<int>(width), static_cast<int>(height),
        static_cast<int>(stride_), static_cast<int>(aligned_height_),
        RK_FORMAT_YCbCr_420_SP);
    }
    im_rect source_rect{
      0, 0, static_cast<int>(meta.width), static_cast<int>(meta.height)};
    im_rect target_rect{
      0, 0, static_cast<int>(width), static_cast<int>(height)};
    im_rect pattern_rect{0, 0, 0, 0};
    rga_buffer_t pattern{};
    const IM_STATUS status = improcess(
      src, dst, pattern, source_rect, target_rect, pattern_rect, -1,
      nullptr, nullptr, 0);
    if (status != IM_STATUS_SUCCESS) {
      error = std::string("RGA scale failed: ") + imStrError_t(status);
      return false;
    }
    return true;
#else
    (void)source;
    (void)destination_fd;
    (void)destination;
    (void)width;
    (void)height;
    error = "RGA support not built";
    return false;
#endif
  }

  VideoScalerConfig config_;
  std::atomic<bool> hardware_{false};
  std::mutex mutex_;
  std::unique_ptr<FramePool> pool_;
  std::vector<Slot> slots_;
  uint32_t width_ = 0;
  uint32_t height_ = 0;
  uint32_t stride_ = 0;
  uint32_t aligned_height_ = 0;
  size_t uv_offset_ = 0;
  size_t bytes_ = 0;
};
}  // namespace

std::unique_ptr<VideoScaler> make_nv12_video_scaler(
  const VideoScalerConfig & config, std::string & error)
{
  error.clear();
  return std::make_unique<Nv12VideoScaler>(config);
}
}  // namespace robot_webrtc::av
