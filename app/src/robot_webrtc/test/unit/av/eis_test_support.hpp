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

#include <fcntl.h>
#include <unistd.h>

#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <string>
#include <vector>

namespace robot_webrtc::av::test
{
inline std::string complete_calibration_json(
  const std::string & version = "test-calib-1")
{
  return std::string("{\n") +
         "  \"calibration_version\": \"" + version + "\",\n" +
         "  \"measured\": {\n" +
         "    \"calibration\": {\n" +
         "      \"camera_intrinsics\": {\n" +
         "        \"K\": [1000.0, 0.0, 960.0, 0.0, 1000.0, 540.0, 0.0, 0.0, 1.0],\n" +
         "        \"D\": [0.0, 0.0, 0.0, 0.0, 0.0],\n" +
         "        \"width\": 1920, \"height\": 1080,\n" +
         "        \"stabilized_width\": 1536, \"stabilized_height\": 864\n" +
         "      },\n" +
         "      \"K_stab\": [1000.0, 0.0, 768.0, 0.0, 1000.0, 432.0, 0.0, 0.0, 1.0],\n" +
         "      \"camera_imu_extrinsics\": {\n" +
         "        \"R_optical_imu\": [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]\n" +
         "      },\n" +
         "      \"time_offset_sec\": 0.0,\n" +
         "      \"readout_time_ms\": 8.0,\n" +
         "      \"readout_direction\": \"top_to_bottom\",\n" +
         "      \"exposure_time_available\": true,\n" +
         "      \"imu_bias\": {\"gyro_dps\": {\"x\": 0.0, \"y\": 0.0, \"z\": 0.0}},\n" +
         "      \"lookahead_frames\": 0\n" +
         "    }\n" +
         "  }\n" +
         "}\n";
}

inline std::string write_temp_file(
  const std::string & content, const std::string & prefix = "robot_webrtc_eis_")
{
  std::string pattern = "/tmp/" + prefix + "XXXXXX";
  std::vector<char> path(pattern.begin(), pattern.end());
  path.push_back('\0');
  const int fd = mkstemp(path.data());
  if (fd < 0) {
    return "";
  }
  const ssize_t written = ::write(fd, content.data(), content.size());
  (void)written;
  ::close(fd);
  return std::string(path.data());
}
}  // namespace robot_webrtc::av::test
