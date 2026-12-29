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
#pragma once

#include <cstddef>
#include <cstdint>
#include <string>

namespace robot_webrtc::av
{
// One buffer dequeued from the capture device.
struct CapturedBuffer
{
  uint32_t slot = 0;
  uint32_t sequence = 0;
  // Driver-supplied frame start (SOF) timestamp on CLOCK_MONOTONIC.
  int64_t capture_ts_mono_ns = 0;
};

struct CaptureDeviceConfig
{
  uint32_t width = 1920;
  uint32_t height = 1080;
  uint32_t buffers = 4;
  uint32_t max_fps = 30;
  std::string video_device = "/dev/video11";
  std::string dma_heap = "/dev/dma_heap/cma";
  std::string ros_frame_id = "mix415_optical_frame";
  std::string camera_model = "imx415_cam0";
  std::string calibration_version;
  // Ticket 22 fallback: V4L2 MMAP buffers copied into CPU-mapped pool slots
  // instead of the mainline V4L2_MEMORY_DMABUF zero-copy path.
  bool mmap_copy = false;
};

struct CaptureGeometry
{
  uint32_t width = 0;
  uint32_t height = 0;
  uint32_t stride = 0;
  uint32_t aligned_height = 0;
  size_t buffer_bytes = 0;
  size_t uv_offset = 0;
};

// Device-facing seam for the capture loop: a V4L2 DMABUF device in
// production, a scripted fake in host tests.
class CaptureDevice
{
public:
  virtual ~CaptureDevice() = default;

  // Negotiate the format, allocate and queue the buffers and start streaming.
  virtual bool start(const CaptureDeviceConfig & config, std::string & error) = 0;
  virtual void stop() = 0;

  virtual CaptureGeometry geometry() const = 0;
  // dmabuf fd and CPU-mapped pointer of one buffer slot.
  virtual bool buffer(
    uint32_t slot, int & dmabuf_fd, void * & data, size_t & capacity) const = 0;

  // Next completed buffer; false when none is ready within timeout_ms.
  virtual bool dequeue(CapturedBuffer & buffer, int timeout_ms) = 0;
  // Give a slot back to the driver once all consumers released it.
  virtual bool requeue(uint32_t slot) = 0;
};
}  // namespace robot_webrtc::av
