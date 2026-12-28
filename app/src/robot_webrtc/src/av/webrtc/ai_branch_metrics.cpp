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
#include "robot_webrtc/av/webrtc/ai_branch_metrics.hpp"

#include "robot_webrtc/av/perception/perception_processor.hpp"
#include "robot_webrtc/av/perception/perception_stage.hpp"

namespace robot_webrtc::av
{
namespace
{
StageLatencySummary window_summary(
  uint64_t count, double p50_ms, double p95_ms, double p99_ms)
{
  StageLatencySummary out;
  out.count = count;
  out.p50_ms = p50_ms;
  out.p95_ms = p95_ms;
  out.p99_ms = p99_ms;
  return out;
}
}  // namespace

AiBranchMetrics ai_branch_metrics_from_stats(
  const PerceptionProcessorStats & processor,
  const PerceptionStageStats & stage)
{
  AiBranchMetrics ai;
  ai.available = true;
  ai.frames = processor.frames_published;
  ai.frames_dropped_ttl = processor.frames_dropped_ttl;
  ai.dispatch_wait = window_summary(
    processor.dispatch_wait_ms_count, processor.dispatch_wait_ms_p50,
    processor.dispatch_wait_ms_p95, processor.dispatch_wait_ms_p99);
  ai.seg_prepare = window_summary(
    stage.seg_prepare_ms_count, stage.seg_prepare_ms_p50,
    stage.seg_prepare_ms_p95, stage.seg_prepare_ms_p99);
  ai.seg = window_summary(
    stage.seg_run_ms_count, stage.seg_run_ms_p50, stage.seg_run_ms_p95,
    stage.seg_run_ms_p99);
  ai.depth_prepare = window_summary(
    stage.depth_prepare_ms_count, stage.depth_prepare_ms_p50,
    stage.depth_prepare_ms_p95, stage.depth_prepare_ms_p99);
  ai.depth = window_summary(
    stage.depth_run_ms_count, stage.depth_run_ms_p50,
    stage.depth_run_ms_p95, stage.depth_run_ms_p99);
  ai.join_wait = window_summary(
    stage.join_ms_count, stage.join_ms_p50, stage.join_ms_p95,
    stage.join_ms_p99);
  ai.postprocess = window_summary(
    processor.postprocess_ms_count, processor.postprocess_ms_p50,
    processor.postprocess_ms_p95, processor.postprocess_ms_p99);
  ai.tracking = window_summary(
    processor.track_ms_count, processor.track_ms_p50,
    processor.track_ms_p95, processor.track_ms_p99);
  ai.fusion = window_summary(
    processor.fusion_ms_count, processor.fusion_ms_p50,
    processor.fusion_ms_p95, processor.fusion_ms_p99);
  ai.compensation = window_summary(
    processor.compensation_ms_count, processor.compensation_ms_p50,
    processor.compensation_ms_p95, processor.compensation_ms_p99);
  // Processor codec_latency covers message serialization (wire "publish");
  // processor publish_latency covers SOF -> serialized total (wire "total").
  ai.publish = window_summary(
    processor.codec_ms_count, processor.codec_ms_p50,
    processor.codec_ms_p95, processor.codec_ms_p99);
  ai.total = window_summary(
    processor.publish_ms_count, processor.publish_ms_p50,
    processor.publish_ms_p95, processor.publish_ms_p99);
  return ai;
}
}  // namespace robot_webrtc::av
