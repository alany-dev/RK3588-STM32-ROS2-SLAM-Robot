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
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL
// THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
// THE SOFTWARE.
#include <gtest/gtest.h>

#include <string>

#include "robot_webrtc/common/capabilities/capabilities.hpp"

TEST(Capabilities, ListsEveryOptionalDependency)
{
  const auto & statuses = robot_webrtc::common::feature_statuses();
  EXPECT_EQ(statuses.size(), 10u);
  const std::string summary = robot_webrtc::common::capability_summary();
  for (const auto & name : {"rknn", "mpp", "rga", "alsa", "opus",
      "webrtc_apm", "libdatachannel", "opencv", "ffmpeg", "eis_gpu"})
  {
    EXPECT_NE(summary.find(std::string(name) + "="), std::string::npos) << name;
  }
}

TEST(Capabilities, UnknownFeatureIsUnavailable)
{
  EXPECT_FALSE(robot_webrtc::common::feature_available("does-not-exist"));
}
