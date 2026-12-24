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
#include "robot_webrtc/av/eis/eis_calibration.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <fstream>
#include <sstream>
#include <string>

#include "robot_webrtc/common/json/json_object.hpp"

namespace robot_webrtc::av
{
namespace
{
using common::JsonArray;
using common::JsonObject;
using common::JsonValue;

constexpr size_t kMaxCalibrationJsonBytes = 262144;

void add_missing(std::vector<std::string> & missing, const std::string & field)
{
  if (std::find(missing.begin(), missing.end(), field) == missing.end()) {
    missing.push_back(field);
  }
}

bool number_value(const JsonValue & value, double & out)
{
  if (!value.is_number() || !std::isfinite(value.number)) {
    return false;
  }
  out = value.number;
  return true;
}

bool string_value(const JsonValue & value, std::string & out)
{
  if (!value.is_string()) {
    return false;
  }
  out = value.text;
  return true;
}

bool parse_matrix(const JsonValue & value, Mat3 & out)
{
  JsonArray items;
  if (!value.as_array(items)) {
    return false;
  }
  if (items.count() == 9) {
    Mat3 result{};
    for (size_t i = 0; i < 9; ++i) {
      JsonValue item;
      if (!items.at(i, item) || !number_value(item, result[i])) {
        return false;
      }
    }
    out = result;
    return true;
  }
  if (items.count() == 3) {
    Mat3 result{};
    for (size_t row = 0; row < 3; ++row) {
      JsonValue row_value;
      JsonArray row_items;
      if (!items.at(row, row_value) || !row_value.as_array(row_items) ||
        row_items.count() != 3)
      {
        return false;
      }
      for (size_t col = 0; col < 3; ++col) {
        JsonValue item;
        if (!row_items.at(col, item) || !number_value(item, result[row * 3 + col])) {
          return false;
        }
      }
    }
    out = result;
    return true;
  }
  return false;
}

bool parse_distortion(const JsonValue & value, double d[5])
{
  JsonArray items;
  if (!value.as_array(items) || items.count() < 4) {
    return false;
  }
  double values[5] = {0.0, 0.0, 0.0, 0.0, 0.0};
  for (size_t i = 0; i < 5 && i < items.count(); ++i) {
    JsonValue item;
    if (!items.at(i, item) || !number_value(item, values[i])) {
      return false;
    }
  }
  for (int i = 0; i < 5; ++i) {
    d[i] = values[i];
  }
  return true;
}

std::string lowercase(std::string value)
{
  std::transform(
    value.begin(), value.end(), value.begin(),
    [](unsigned char c) {return static_cast<char>(std::tolower(c));});
  return value;
}

std::string normalize_direction(const std::string & raw)
{
  const std::string value = lowercase(raw);
  if (value == "top_to_bottom" || value == "top-to-bottom" ||
    value == "top_down" || value == "top-to-bottom-readout")
  {
    return "top_to_bottom";
  }
  if (value == "bottom_to_top" || value == "bottom-to-top" ||
    value == "bottom_up")
  {
    return "bottom_to_top";
  }
  return "";
}

bool child_value(const JsonValue & object, const char * key, JsonValue & out)
{
  return common::json_object_field(object, key, out);
}

}  // namespace

CameraIntrinsics EisCalibration::intrinsics() const
{
  CameraIntrinsics intrinsics;
  intrinsics.fx = fx;
  intrinsics.fy = fy;
  intrinsics.cx = cx;
  intrinsics.cy = cy;
  intrinsics.k1 = d[0];
  intrinsics.k2 = d[1];
  intrinsics.p1 = d[2];
  intrinsics.p2 = d[3];
  intrinsics.k3 = d[4];
  return intrinsics;
}

Mat3 EisCalibration::intrinsics_matrix() const
{
  return robot_webrtc::av::intrinsics_matrix(intrinsics());
}

EisCalibrationLoad parse_eis_calibration_json(const std::string & json_text)
{
  EisCalibrationLoad load;
  load.file_loaded = true;
  if (json_text.size() > kMaxCalibrationJsonBytes) {
    load.error = "calibration JSON is too large";
    return load;
  }
  JsonObject root;
  std::string parse_error;
  if (!root.parse(json_text.data(), json_text.size(), parse_error)) {
    load.error = parse_error;
    return load;
  }

  JsonValue value;
  std::string version;
  if (root.get("calibration_version", value) &&
    string_value(value, version) && !version.empty())
  {
    load.calibration.version = version;
    load.version = version;
  } else {
    add_missing(load.missing_fields, "calibration_version");
  }

  JsonValue measured;
  JsonValue calibration;
  if (!root.get("measured", measured) || !measured.is_object() ||
    !child_value(measured, "calibration", calibration) || !calibration.is_object())
  {
    add_missing(load.missing_fields, "measured.calibration");
    return load;
  }

  JsonValue camera;
  const bool has_camera =
    child_value(calibration, "camera_intrinsics", camera) && camera.is_object();

  Mat3 k_matrix = mat3_identity();
  JsonValue k_value;
  if (has_camera && child_value(camera, "K", k_value) && parse_matrix(k_value, k_matrix) &&
    std::fabs(k_matrix[1]) <= 1e-6 && std::fabs(k_matrix[3]) <= 1e-6 &&
    std::fabs(k_matrix[6]) <= 1e-9 && std::fabs(k_matrix[7]) <= 1e-9 &&
    std::fabs(k_matrix[8] - 1.0) <= 1e-6 &&
    k_matrix[0] > 0.0 && k_matrix[4] > 0.0)
  {
    load.calibration.fx = k_matrix[0];
    load.calibration.fy = k_matrix[4];
    load.calibration.cx = k_matrix[2];
    load.calibration.cy = k_matrix[5];
  } else {
    add_missing(load.missing_fields, "camera_intrinsics.K");
  }

  double d[5] = {0.0, 0.0, 0.0, 0.0, 0.0};
  JsonValue d_value;
  if (has_camera && child_value(camera, "D", d_value) && parse_distortion(d_value, d)) {
    for (int i = 0; i < 5; ++i) {
      load.calibration.d[i] = d[i];
    }
  } else {
    add_missing(load.missing_fields, "camera_intrinsics.D");
  }

  if (has_camera) {
    JsonValue width_value;
    JsonValue height_value;
    double width = 0.0;
    double height = 0.0;
    if (child_value(camera, "width", width_value) &&
      number_value(width_value, width) &&
      child_value(camera, "height", height_value) &&
      number_value(height_value, height) &&
      width > 0.0 && height > 0.0)
    {
      load.calibration.source_width = static_cast<uint32_t>(width);
      load.calibration.source_height = static_cast<uint32_t>(height);
    }
    JsonValue stabilized_width_value;
    JsonValue stabilized_height_value;
    double stabilized_width = 0.0;
    double stabilized_height = 0.0;
    if (child_value(camera, "stabilized_width", stabilized_width_value) &&
      number_value(stabilized_width_value, stabilized_width) &&
      child_value(camera, "stabilized_height", stabilized_height_value) &&
      number_value(stabilized_height_value, stabilized_height) &&
      stabilized_width > 0.0 && stabilized_height > 0.0)
    {
      load.calibration.stabilized_width = static_cast<uint32_t>(stabilized_width);
      load.calibration.stabilized_height = static_cast<uint32_t>(stabilized_height);
    }
  }
  if (load.calibration.stabilized_width > load.calibration.source_width ||
    load.calibration.stabilized_height > load.calibration.source_height ||
    (load.calibration.stabilized_width % 2) != 0 ||
    (load.calibration.stabilized_height % 2) != 0 ||
    load.calibration.stabilized_width == 0 ||
    load.calibration.stabilized_height == 0)
  {
    add_missing(load.missing_fields, "camera_intrinsics.stabilized_size");
  }
  load.calibration.crop_fraction =
    static_cast<double>(load.calibration.stabilized_width) /
    static_cast<double>(std::max<uint32_t>(1, load.calibration.source_width));

  Mat3 k_stab = mat3_identity();
  JsonValue k_stab_value;
  Mat3 k_stab_inverse;
  if (child_value(calibration, "K_stab", k_stab_value) &&
    parse_matrix(k_stab_value, k_stab) &&
    mat3_invert(k_stab, k_stab_inverse) &&
    k_stab[0] > 0.0 && k_stab[4] > 0.0)
  {
    load.calibration.k_stab = k_stab;
  } else {
    add_missing(load.missing_fields, "K_stab");
  }

  Mat3 r_optical_imu = mat3_identity();
  JsonValue extrinsics;
  JsonValue r_value;
  if (child_value(calibration, "camera_imu_extrinsics", extrinsics) &&
    extrinsics.is_object() &&
    child_value(extrinsics, "R_optical_imu", r_value) &&
    parse_matrix(r_value, r_optical_imu) &&
    mat3_is_rotation(r_optical_imu))
  {
    load.calibration.r_optical_imu = r_optical_imu;
  } else {
    add_missing(load.missing_fields, "R_optical_imu");
  }

  double time_offset = 0.0;
  JsonValue time_offset_value;
  if (child_value(calibration, "time_offset_sec", time_offset_value) &&
    number_value(time_offset_value, time_offset))
  {
    load.calibration.time_offset_sec = time_offset;
  } else {
    add_missing(load.missing_fields, "time_offset_sec");
  }

  double readout_ms = 0.0;
  JsonValue readout_value;
  if (child_value(calibration, "readout_time_ms", readout_value) &&
    number_value(readout_value, readout_ms) &&
    readout_ms > 0.0 && readout_ms < 1000.0)
  {
    load.calibration.readout_time_ms = readout_ms;
  } else {
    add_missing(load.missing_fields, "readout_time_ms");
  }

  JsonValue direction_value;
  std::string direction;
  if (child_value(calibration, "readout_direction", direction_value) &&
    string_value(direction_value, direction) &&
    !normalize_direction(direction).empty())
  {
    load.calibration.readout_direction = normalize_direction(direction);
  } else {
    add_missing(load.missing_fields, "readout_direction");
  }

  bool exposure_available = false;
  JsonValue exposure_value;
  if (child_value(calibration, "exposure_time_available", exposure_value) &&
    exposure_value.is_bool())
  {
    exposure_available = exposure_value.boolean;
  } else {
    JsonValue exposure_path_value;
    std::string exposure_path;
    if (child_value(calibration, "exposure_time_path", exposure_path_value) &&
      string_value(exposure_path_value, exposure_path) &&
      !exposure_path.empty() &&
      lowercase(exposure_path).find("unavailable") == std::string::npos)
    {
      exposure_available = true;
    }
  }
  load.calibration.exposure_time_available = exposure_available;
  if (!exposure_available) {
    add_missing(load.missing_fields, "per_frame_exposure_time");
  }

  JsonValue imu_bias;
  JsonValue gyro_bias;
  JsonValue bx_value;
  JsonValue by_value;
  JsonValue bz_value;
  double bx = 0.0;
  double by = 0.0;
  double bz = 0.0;
  if (child_value(calibration, "imu_bias", imu_bias) && imu_bias.is_object() &&
    child_value(imu_bias, "gyro_dps", gyro_bias) && gyro_bias.is_object() &&
    child_value(gyro_bias, "x", bx_value) && number_value(bx_value, bx) &&
    child_value(gyro_bias, "y", by_value) && number_value(by_value, by) &&
    child_value(gyro_bias, "z", bz_value) && number_value(bz_value, bz))
  {
    load.calibration.gyro_bias_dps[0] = bx;
    load.calibration.gyro_bias_dps[1] = by;
    load.calibration.gyro_bias_dps[2] = bz;
  } else {
    add_missing(load.missing_fields, "imu_bias.gyro_dps");
  }

  double lookahead = 0.0;
  JsonValue lookahead_value;
  if (child_value(calibration, "lookahead_frames", lookahead_value) &&
    number_value(lookahead_value, lookahead) && lookahead >= 0.0)
  {
    load.calibration.lookahead_frames = static_cast<uint32_t>(lookahead);
  }

  load.complete = load.error.empty() && load.missing_fields.empty();
  if (load.complete) {
    load.version = load.calibration.version;
  }
  return load;
}

EisCalibrationLoad load_eis_calibration_file(const std::string & path)
{
  EisCalibrationLoad load;
  if (path.empty()) {
    load.error = "calibration_file_not_set";
    return load;
  }
  std::ifstream file(path);
  if (!file) {
    load.error = "cannot read calibration file: " + path;
    return load;
  }
  std::stringstream buffer;
  buffer << file.rdbuf();
  load = parse_eis_calibration_json(buffer.str());
  load.file_loaded = true;
  return load;
}
}  // namespace robot_webrtc::av
