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
#include "robot_webrtc/av/image/debug_tap.hpp"

#include <linux/dma-buf.h>
#include <sys/ioctl.h>

#include <cstring>

namespace robot_webrtc::av
{
namespace
{
void dmabuf_cpu_sync(int fd, uint64_t flags)
{
  if (fd < 0) {
    return;
  }
  dma_buf_sync sync;
  std::memset(&sync, 0, sizeof(sync));
  sync.flags = flags;
  ioctl(fd, DMA_BUF_IOCTL_SYNC, &sync);
}
}  // namespace

DebugTap::DebugTap(size_t width, size_t height, int64_t min_period_ns)
: width_(width), height_(height), pacer_(min_period_ns)
{
}

TapOfferResult DebugTap::offer(
  const FrameLease & lease, int64_t now_ns, bool subscribers_exist)
{
  std::lock_guard<std::mutex> lock(mutex_);
  stats_.offers++;
  if (!lease.valid()) {
    return TapOfferResult::kInvalidLease;
  }
  if (!subscribers_exist) {
    stats_.dropped_no_subscriber++;
    return TapOfferResult::kNoSubscriber;
  }
  if (!pacer_.accept(now_ns)) {
    stats_.dropped_rate_limited++;
    return TapOfferResult::kRateLimited;
  }
  stats_.accepted++;
  if (latest_.valid()) {
    stats_.replaced_latest++;
  }
  // Assigning over the previous lease releases it here (outside caller lock).
  latest_ = lease;
  return TapOfferResult::kAccepted;
}

FrameLease DebugTap::take()
{
  std::lock_guard<std::mutex> lock(mutex_);
  FrameLease result = latest_;
  latest_ = FrameLease();
  if (result.valid()) {
    stats_.taken++;
  }
  return result;
}

bool DebugTap::convert_to_rgb8(
  const FrameLease & lease, std::vector<uint8_t> & rgb_data, std::string & error)
{
  if (!lease.valid()) {
    error = "invalid lease";
    return false;
  }
  const FrameMeta & meta = lease.meta();
  if (meta.width != width_ || meta.height != height_) {
    error = "frame size does not match debug tap configuration";
    return false;
  }
  const size_t needed = static_cast<size_t>(meta.width) * meta.height * 3;
  rgb_data.resize(needed);
  const uint8_t * src = static_cast<const uint8_t *>(lease.data());
  const int fd = lease.dmabuf_fd();
  dmabuf_cpu_sync(fd, DMA_BUF_SYNC_START | DMA_BUF_SYNC_READ);
  const bool ok = nv12_to_rgb8(
    src, meta.width, meta.height, meta.stride,
    static_cast<uint32_t>(meta.uv_offset), lease.capacity(),
    rgb_data.data(), rgb_data.size());
  dmabuf_cpu_sync(fd, DMA_BUF_SYNC_END | DMA_BUF_SYNC_READ);
  if (!ok) {
    error = "nv12_to_rgb8 rejected frame layout";
    rgb_data.clear();
    return false;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  stats_.rgb_bytes_copied += needed;
  return true;
}

void DebugTap::note_publish(bool success)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (success) {
    stats_.published++;
  } else {
    stats_.publish_failed++;
  }
}

void DebugTap::reset()
{
  std::lock_guard<std::mutex> lock(mutex_);
  latest_ = FrameLease();
  pacer_.reset();
}

DebugTapStats DebugTap::stats() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return stats_;
}
}  // namespace robot_webrtc::av
