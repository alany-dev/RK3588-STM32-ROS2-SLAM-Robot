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

#include "robot_webrtc/av/perception/perception_processor.hpp"
#include "robot_webrtc/av/perception/perception_stage.hpp"
#include "robot_webrtc/av/webrtc/media_stats.hpp"

namespace robot_webrtc::av
{
// ROS-free mapping from the perception stage/processor per-window statistics
// to the AI branch section of media_stats.  Each stage carries its accumulator's
// actual sampled count and p50/p95/p99; last_ms/mean_ms are not collected for
// these rolling windows and stay zero (the wire schema only emits
// count/p50_ms/p95_ms/p99_ms for AI stages).
AiBranchMetrics ai_branch_metrics_from_stats(
  const PerceptionProcessorStats & processor,
  const PerceptionStageStats & stage);
}  // namespace robot_webrtc::av
