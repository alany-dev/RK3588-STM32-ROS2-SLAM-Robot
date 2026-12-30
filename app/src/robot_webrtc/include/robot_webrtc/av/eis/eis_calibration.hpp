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

#include "robot_webrtc/av/eis/eis_math.hpp"

namespace robot_webrtc::av
{
// Versioned runtime calibration record (robot-calibration-v1 YAML, written by
// the robot_calibration package) or the legacy ticket-02 JSON record
// (tools/webrtc/media/eis_calibration_record.json).  EIS must stay bypassed
// unless every required field is present, finite and consistent.
struct EisCalibration
{
  std::string version;
  uint32_t source_width = 1920;
  uint32_t source_height = 1080;
  uint32_t stabilized_width = 1536;
  uint32_t stabilized_height = 864;

  double fx = 0.0;
  double fy = 0.0;
  double cx = 0.0;
  double cy = 0.0;
  double d[5] = {0.0, 0.0, 0.0, 0.0, 0.0};  // k1, k2, p1, p2, k3

  Mat3 k_stab = mat3_identity();
  Mat3 r_optical_imu = mat3_identity();
  double time_offset_sec = 0.0;
  double readout_time_ms = 0.0;
  std::string readout_direction;  // "top_to_bottom" or "bottom_to_top"
  bool exposure_time_available = false;
  double gyro_bias_dps[3] = {0.0, 0.0, 0.0};
  uint32_t lookahead_frames = 0;
  double crop_fraction = 0.8;

  CameraIntrinsics intrinsics() const;
  Mat3 intrinsics_matrix() const;
  bool readout_top_to_bottom() const {return readout_direction == "top_to_bottom";}
};

struct EisCalibrationLoad
{
  bool file_loaded = false;
  bool complete = false;
  std::string version;
  std::vector<std::string> missing_fields;
  std::string error;
  EisCalibration calibration;
};

EisCalibrationLoad load_eis_calibration_file(const std::string & path);
EisCalibrationLoad parse_eis_calibration_json(const std::string & json_text);
}  // namespace robot_webrtc::av
