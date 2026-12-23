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
#include "robot_webrtc/av/capture/v4l2_capture.hpp"

#include <fcntl.h>
#include <linux/videodev2.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>

namespace robot_webrtc::av
{
V4L2CaptureDevice::~V4L2CaptureDevice()
{
  stop();
}

bool V4L2CaptureDevice::start(const CaptureDeviceConfig & config, std::string & error)
{
  stop();
  fd_ = ::open(config.video_device.c_str(), O_RDWR | O_NONBLOCK | O_CLOEXEC);
  if (fd_ < 0) {
    error = "open " + config.video_device + ": " + std::strerror(errno);
    return false;
  }

  v4l2_capability cap;
  std::memset(&cap, 0, sizeof(cap));
  if (::ioctl(fd_, VIDIOC_QUERYCAP, &cap) < 0) {
    error = "VIDIOC_QUERYCAP: " + std::string(std::strerror(errno));
    close_device();
    return false;
  }
  if (!(cap.capabilities & V4L2_CAP_VIDEO_CAPTURE_MPLANE) ||
    !(cap.capabilities & V4L2_CAP_STREAMING))
  {
    error = config.video_device + " is not a multi-planar streaming capture device";
    close_device();
    return false;
  }

  v4l2_format fmt;
  std::memset(&fmt, 0, sizeof(fmt));
  fmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
  fmt.fmt.pix_mp.width = config.width;
  fmt.fmt.pix_mp.height = config.height;
  fmt.fmt.pix_mp.pixelformat = V4L2_PIX_FMT_NV12;
  fmt.fmt.pix_mp.field = V4L2_FIELD_NONE;
  fmt.fmt.pix_mp.num_planes = 1;
  if (::ioctl(fd_, VIDIOC_S_FMT, &fmt) < 0) {
    error = "VIDIOC_S_FMT NV12: " + std::string(std::strerror(errno));
    close_device();
    return false;
  }
  if (fmt.fmt.pix_mp.pixelformat != V4L2_PIX_FMT_NV12) {
    error = "driver did not accept NV12";
    close_device();
    return false;
  }
  geometry_.width = fmt.fmt.pix_mp.width;
  geometry_.height = fmt.fmt.pix_mp.height;
  geometry_.stride = fmt.fmt.pix_mp.plane_fmt[0].bytesperline;
  if (geometry_.stride == 0) {
    geometry_.stride = geometry_.width;
  }
  geometry_.aligned_height = (geometry_.height + 15u) & ~15u;
  geometry_.uv_offset = static_cast<size_t>(geometry_.stride) * geometry_.aligned_height;
  geometry_.buffer_bytes = geometry_.uv_offset * 3 / 2;
  if (geometry_.width == 0 || geometry_.height == 0 ||
    geometry_.stride < geometry_.width || (geometry_.stride % 2) != 0 ||
    (geometry_.width % 2) != 0)
  {
    error = "driver returned unsupported NV12 geometry";
    close_device();
    return false;
  }

  v4l2_requestbuffers req;
  std::memset(&req, 0, sizeof(req));
  req.count = config.buffers;
  req.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
  req.memory = V4L2_MEMORY_DMABUF;
  if (::ioctl(fd_, VIDIOC_REQBUFS, &req) < 0) {
    error = "VIDIOC_REQBUFS DMABUF: " + std::string(std::strerror(errno));
    close_device();
    return false;
  }
  buffer_count_ = req.count;
  if (buffer_count_ == 0 || buffer_count_ > config.buffers) {
    error = "driver granted an unexpected buffer count";
    close_device();
    return false;
  }
  buffers_.resize(buffer_count_);
  for (uint32_t i = 0; i < buffer_count_; ++i) {
    if (!buffers_[i].allocate(config.dma_heap, geometry_.buffer_bytes, error)) {
      close_device();
      return false;
    }
    if (!queue_buffer(i, error)) {
      close_device();
      return false;
    }
  }
  int type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
  if (::ioctl(fd_, VIDIOC_STREAMON, &type) < 0) {
    error = "VIDIOC_STREAMON: " + std::string(std::strerror(errno));
    close_device();
    return false;
  }
  streaming_ = true;
  return true;
}

void V4L2CaptureDevice::stop()
{
  if (fd_ >= 0 && streaming_) {
    int type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    ::ioctl(fd_, VIDIOC_STREAMOFF, &type);
    streaming_ = false;
  }
  if (fd_ >= 0 && buffer_count_ > 0) {
    v4l2_requestbuffers req;
    std::memset(&req, 0, sizeof(req));
    req.count = 0;
    req.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    req.memory = V4L2_MEMORY_DMABUF;
    ::ioctl(fd_, VIDIOC_REQBUFS, &req);
  }
  buffers_.clear();
  buffer_count_ = 0;
  close_device();
}

void V4L2CaptureDevice::close_device()
{
  if (fd_ >= 0) {
    ::close(fd_);
    fd_ = -1;
  }
}

bool V4L2CaptureDevice::buffer(
  uint32_t slot, int & dmabuf_fd, void * & data, size_t & capacity) const
{
  if (slot >= buffers_.size() || !buffers_[slot].valid()) {
    return false;
  }
  dmabuf_fd = buffers_[slot].fd();
  data = buffers_[slot].data();
  capacity = buffers_[slot].length();
  return true;
}

bool V4L2CaptureDevice::queue_buffer(uint32_t slot, std::string & error)
{
  v4l2_buffer b;
  v4l2_plane planes[1];
  std::memset(&b, 0, sizeof(b));
  std::memset(planes, 0, sizeof(planes));
  b.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
  b.memory = V4L2_MEMORY_DMABUF;
  b.index = slot;
  b.m.planes = planes;
  b.length = 1;
  planes[0].m.fd = buffers_[slot].fd();
  planes[0].length = static_cast<uint32_t>(buffers_[slot].length());
  if (::ioctl(fd_, VIDIOC_QBUF, &b) < 0) {
    error = "VIDIOC_QBUF(" + std::to_string(slot) + "): " + std::strerror(errno);
    return false;
  }
  return true;
}

bool V4L2CaptureDevice::requeue(uint32_t slot)
{
  if (fd_ < 0 || slot >= buffer_count_) {
    return false;
  }
  std::string error;
  return queue_buffer(slot, error);
}

bool V4L2CaptureDevice::dequeue(CapturedBuffer & buffer, int timeout_ms)
{
  if (fd_ < 0 || !streaming_) {
    return false;
  }
  pollfd pfd;
  pfd.fd = fd_;
  pfd.events = POLLIN;
  pfd.revents = 0;
  const int ready = ::poll(&pfd, 1, timeout_ms);
  if (ready <= 0) {
    return false;
  }
  v4l2_buffer b;
  v4l2_plane planes[1];
  std::memset(&b, 0, sizeof(b));
  std::memset(planes, 0, sizeof(planes));
  b.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
  b.memory = V4L2_MEMORY_DMABUF;
  b.m.planes = planes;
  b.length = 1;
  if (::ioctl(fd_, VIDIOC_DQBUF, &b) < 0) {
    return false;
  }
  if (b.flags & V4L2_BUF_FLAG_ERROR) {
    // Corrupted frame from the driver; return the buffer and let the caller
    // retry on the next poll instead of handing bad pixels downstream.
    std::string ignored;
    queue_buffer(b.index, ignored);
    return false;
  }
  buffer.slot = b.index;
  buffer.sequence = b.sequence;
  buffer.capture_ts_mono_ns =
    static_cast<int64_t>(b.timestamp.tv_sec) * 1'000'000'000LL +
    static_cast<int64_t>(b.timestamp.tv_usec) * 1'000LL;
  return true;
}
}  // namespace robot_webrtc::av
