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

#include <cstdint>
#include <string>
#include <vector>

#include "robot_webrtc/av/capture/capture_device.hpp"
#include "robot_webrtc/av/frame/dma_buffer.hpp"

namespace robot_webrtc::av
{
// V4L2 multi-planar NV12 capture with DMA-BUF import from dma-heap.
// Mirrors the board-validated path in tools/webrtc/media/media_eis_bench.cpp:
// V4L2_MEMORY_DMABUF, stride from S_FMT, buffer size for ALIGN(height, 16),
// SOF/sequence from DQBUF.
class V4L2CaptureDevice : public CaptureDevice
{
public:
  V4L2CaptureDevice() = default;
  ~V4L2CaptureDevice() override;

  bool start(const CaptureDeviceConfig & config, std::string & error) override;
  void stop() override;
  CaptureGeometry geometry() const override {return geometry_;}
  bool buffer(
    uint32_t slot, int & dmabuf_fd, void * & data, size_t & capacity) const override;
  bool dequeue(CapturedBuffer & buffer, int timeout_ms) override;
  bool requeue(uint32_t slot) override;

  int device_fd() const {return fd_;}
  bool using_mmap_copy() const {return using_mmap_copy_;}
  // 0 after a clean dequeue/timeout, otherwise the errno or EIO for a
  // driver-reported bad frame.  The capture supervisor uses this to trigger
  // the MMAP + CPU copy fallback after the configured failure threshold.
  int last_dequeue_errno() const {return last_dequeue_errno_;}

private:
  bool queue_buffer(uint32_t slot, std::string & error);
  bool start_dmabuf(const CaptureDeviceConfig & config, std::string & error);
  bool start_mmap_copy(const CaptureDeviceConfig & config, std::string & error);
  bool configure_format(const CaptureDeviceConfig & config, std::string & error);
  void close_device();
  void release_mmaps();

  int fd_ = -1;
  bool streaming_ = false;
  bool using_mmap_copy_ = false;
  int last_dequeue_errno_ = 0;
  CaptureGeometry geometry_;
  uint32_t buffer_count_ = 0;
  std::vector<DmaHeapBuffer> buffers_;
  std::vector<std::vector<uint8_t>> host_buffers_;
  std::vector<void *> mmap_buffers_;
  std::vector<size_t> mmap_lengths_;
  std::vector<uint32_t> free_copy_slots_;
  std::string dma_heap_;
};
}  // namespace robot_webrtc::av
