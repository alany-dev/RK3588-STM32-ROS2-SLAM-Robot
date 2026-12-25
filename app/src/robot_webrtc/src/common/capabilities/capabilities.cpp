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
#include "robot_webrtc/common/capabilities/capabilities.hpp"

#include "robot_webrtc/features.hpp"

namespace robot_webrtc::common
{
const std::vector<FeatureStatus> & feature_statuses()
{
  static const std::vector<FeatureStatus> statuses = {
    {"rknn", ROBOT_WEBRTC_HAVE_RKNN != 0},
    {"mpp", ROBOT_WEBRTC_HAVE_MPP != 0},
    {"rga", ROBOT_WEBRTC_HAVE_RGA != 0},
    {"alsa", ROBOT_WEBRTC_HAVE_ALSA != 0},
    {"opus", ROBOT_WEBRTC_HAVE_OPUS != 0},
    {"webrtc_apm", ROBOT_WEBRTC_HAVE_WEBRTC_APM != 0},
    {"libdatachannel", ROBOT_WEBRTC_HAVE_LIBDATACHANNEL != 0},
    {"opencv", ROBOT_WEBRTC_HAVE_OPENCV != 0},
    {"ffmpeg", ROBOT_WEBRTC_HAVE_FFMPEG != 0},
    {"eis_gpu", ROBOT_WEBRTC_HAVE_EIS_GPU != 0},
  };
  return statuses;
}

bool feature_available(const std::string & name)
{
  for (const auto & status : feature_statuses()) {
    if (status.name == name) {
      return status.available;
    }
  }
  return false;
}

std::string capability_summary()
{
  std::string summary;
  for (const auto & status : feature_statuses()) {
    if (!summary.empty()) {
      summary += " ";
    }
    summary += status.name + "=" + (status.available ? "found" : "missing");
  }
  return summary;
}
}  // namespace robot_webrtc::common
