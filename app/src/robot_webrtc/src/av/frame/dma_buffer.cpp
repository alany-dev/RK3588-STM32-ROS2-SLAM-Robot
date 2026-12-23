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
#include "robot_webrtc/av/frame/dma_buffer.hpp"

#include <fcntl.h>
#include <linux/dma-heap.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>
#include <utility>

namespace robot_webrtc::av
{
DmaHeapBuffer::~DmaHeapBuffer()
{
  release();
}

DmaHeapBuffer::DmaHeapBuffer(DmaHeapBuffer && other) noexcept
: fd_(other.fd_), data_(other.data_), length_(other.length_)
{
  other.fd_ = -1;
  other.data_ = nullptr;
  other.length_ = 0;
}

DmaHeapBuffer & DmaHeapBuffer::operator=(DmaHeapBuffer && other) noexcept
{
  if (this != &other) {
    release();
    fd_ = other.fd_;
    data_ = other.data_;
    length_ = other.length_;
    other.fd_ = -1;
    other.data_ = nullptr;
    other.length_ = 0;
  }
  return *this;
}

bool DmaHeapBuffer::allocate(
  const std::string & heap_path, size_t length, std::string & error)
{
  release();
  const int heap_fd = ::open(heap_path.c_str(), O_RDWR | O_CLOEXEC);
  if (heap_fd < 0) {
    error = "cannot open dma-heap " + heap_path + ": " + std::strerror(errno);
    return false;
  }
  dma_heap_allocation_data request;
  std::memset(&request, 0, sizeof(request));
  request.len = length;
  request.fd_flags = O_RDWR | O_CLOEXEC;
  if (::ioctl(heap_fd, DMA_HEAP_IOCTL_ALLOC, &request) < 0) {
    error = "DMA_HEAP_IOCTL_ALLOC(" + std::to_string(length) + ") failed: " +
      std::strerror(errno);
    ::close(heap_fd);
    return false;
  }
  ::close(heap_fd);
  void * map = ::mmap(nullptr, length, PROT_READ | PROT_WRITE, MAP_SHARED, request.fd, 0);
  if (map == MAP_FAILED) {
    error = "mmap dma-buf failed: " + std::string(std::strerror(errno));
    ::close(request.fd);
    return false;
  }
  fd_ = static_cast<int>(request.fd);
  data_ = map;
  length_ = length;
  return true;
}

void DmaHeapBuffer::release()
{
  if (data_ != nullptr) {
    ::munmap(data_, length_);
    data_ = nullptr;
  }
  if (fd_ >= 0) {
    ::close(fd_);
    fd_ = -1;
  }
  length_ = 0;
}
}  // namespace robot_webrtc::av
