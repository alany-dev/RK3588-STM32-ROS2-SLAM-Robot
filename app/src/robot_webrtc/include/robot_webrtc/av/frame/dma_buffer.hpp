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
#include <string>

namespace robot_webrtc::av
{
// Owns a dma-heap allocation plus its shared CPU mapping.  Used for the
// capture buffer pool (V4L2_MEMORY_DMABUF import).
class DmaHeapBuffer
{
public:
  DmaHeapBuffer() = default;
  ~DmaHeapBuffer();
  DmaHeapBuffer(const DmaHeapBuffer &) = delete;
  DmaHeapBuffer & operator=(const DmaHeapBuffer &) = delete;
  DmaHeapBuffer(DmaHeapBuffer && other) noexcept;
  DmaHeapBuffer & operator=(DmaHeapBuffer && other) noexcept;

  bool allocate(const std::string & heap_path, size_t length, std::string & error);
  void release();

  bool valid() const {return fd_ >= 0 && data_ != nullptr;}
  int fd() const {return fd_;}
  void * data() const {return data_;}
  size_t length() const {return length_;}

private:
  int fd_ = -1;
  void * data_ = nullptr;
  size_t length_ = 0;
};
}  // namespace robot_webrtc::av
