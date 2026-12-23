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
#include "robot_webrtc/common/time/frame_pacer.hpp"

namespace robot_webrtc::common
{
FramePacer::FramePacer(int64_t period_ns, int64_t tolerance_ns)
: period_ns_(period_ns), tolerance_ns_(tolerance_ns)
{
}

bool FramePacer::accept(int64_t now_ns)
{
  if (!has_accept_) {
    has_accept_ = true;
    last_accept_ns_ = now_ns;
    return true;
  }
  if (now_ns - last_accept_ns_ >= period_ns_ - tolerance_ns_) {
    last_accept_ns_ = now_ns;
    return true;
  }
  return false;
}

void FramePacer::reset()
{
  last_accept_ns_ = 0;
  has_accept_ = false;
}

int64_t FramePacer::period_ns() const
{
  return period_ns_;
}

int64_t FramePacer::last_accept_ns() const
{
  return has_accept_ ? last_accept_ns_ : 0;
}
}  // namespace robot_webrtc::common
