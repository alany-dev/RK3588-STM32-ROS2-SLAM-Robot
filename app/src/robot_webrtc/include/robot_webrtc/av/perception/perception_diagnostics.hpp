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

#include <string>
#include <vector>

#include "robot_webrtc/av/perception/perception_stage.hpp"

namespace robot_webrtc::av
{
struct PerceptionProcessorStats;

struct PerceptionDiagnosticField
{
  std::string key;
  std::string value;
};

// ROS-free key/value formatting for the AV node perception.* diagnostics
// block.  `fallback_error` keeps the startup error when the stage has none.
std::vector<PerceptionDiagnosticField> perception_diagnostics_fields(
  const PerceptionStageStatus & status, const std::string & fallback_error);

// Key/value formatting for the ticket-20 post-processing/fusion/compensation/
// av-perception pipeline statistics (perception.pipeline.*).
std::vector<PerceptionDiagnosticField> perception_processor_diagnostics_fields(
  const PerceptionProcessorStats & stats);
}  // namespace robot_webrtc::av
