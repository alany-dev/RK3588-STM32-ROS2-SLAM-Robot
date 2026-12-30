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

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

namespace robot_webrtc::av
{
namespace
{
constexpr size_t kMaxCalibrationBytes = 262144;

void add_missing(std::vector<std::string> & missing, const std::string & field)
{
  if (std::find(missing.begin(), missing.end(), field) == missing.end()) {
    missing.push_back(field);
  }
}

bool node_valid(const YAML::Node & node)
{
  return node && !node.IsNull();
}

YAML::Node map_child(const YAML::Node & parent, const char * key)
{
  if (!parent || !parent.IsMap()) {
    return YAML::Node();
  }
  YAML::Node value = parent[key];
  if (!node_valid(value)) {
    return YAML::Node();
  }
  return value;
}

bool number_value(const YAML::Node & node, double & out)
{
  if (!node_valid(node) || !node.IsScalar()) {
    return false;
  }
  try {
    const double value = node.as<double>();
    if (!std::isfinite(value)) {
      return false;
    }
    out = value;
    return true;
  } catch (const YAML::Exception &) {
    return false;
  }
}

bool string_value(const YAML::Node & node, std::string & out)
{
  if (!node_valid(node) || !node.IsScalar()) {
    return false;
  }
  try {
    out = node.as<std::string>();
    return true;
  } catch (const YAML::Exception &) {
    return false;
  }
}

bool sequence_number(const YAML::Node & node, size_t index, double & out)
{
  if (!node_valid(node) || !node.IsSequence() || index >= node.size()) {
    return false;
  }
  return number_value(node[index], out);
}

bool parse_matrix(const YAML::Node & value, Mat3 & out)
{
  if (!node_valid(value)) {
    return false;
  }
  YAML::Node data = value;
  if (value.IsMap()) {
    data = map_child(value, "data");
    if (!node_valid(data)) {
      return false;
    }
  }
  if (!data.IsSequence()) {
    return false;
  }
  if (data.size() == 9) {
    Mat3 result{};
    for (size_t i = 0; i < 9; ++i) {
      if (!sequence_number(data, i, result[i])) {
        return false;
      }
    }
    out = result;
    return true;
  }
  if (data.size() == 3) {
    Mat3 result{};
    for (size_t row = 0; row < 3; ++row) {
      const YAML::Node row_node = data[row];
      if (!row_node.IsSequence() || row_node.size() != 3) {
        return false;
      }
      for (size_t col = 0; col < 3; ++col) {
        if (!sequence_number(row_node, col, result[row * 3 + col])) {
          return false;
        }
      }
    }
    out = result;
    return true;
  }
  return false;
}

bool parse_distortion(const YAML::Node & value, double d[5])
{
  if (!node_valid(value)) {
    return false;
  }
  YAML::Node data = value;
  if (value.IsMap()) {
    data = map_child(value, "data");
    if (!node_valid(data)) {
      return false;
    }
  }
  if (!data.IsSequence() || data.size() < 4) {
    return false;
  }
  double values[5] = {0.0, 0.0, 0.0, 0.0, 0.0};
  for (size_t i = 0; i < 5 && i < data.size(); ++i) {
    if (!sequence_number(data, i, values[i])) {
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

// Pick the first defined value from the new flat schema or the legacy
// ticket-02 JSON record (measured.calibration.*).
YAML::Node pick(const YAML::Node & first, const YAML::Node & second)
{
  if (node_valid(first)) {
    return first;
  }
  return second;
}

Mat3 rpy_to_matrix(double roll, double pitch, double yaw)
{
  const double cr = std::cos(roll);
  const double sr = std::sin(roll);
  const double cp = std::cos(pitch);
  const double sp = std::sin(pitch);
  const double cy = std::cos(yaw);
  const double sy = std::sin(yaw);
  const Mat3 rx = {1.0, 0.0, 0.0, 0.0, cr, -sr, 0.0, sr, cr};
  const Mat3 ry = {cp, 0.0, sp, 0.0, 1.0, 0.0, -sp, 0.0, cp};
  const Mat3 rz = {cy, -sy, 0.0, sy, cy, 0.0, 0.0, 0.0, 1.0};
  return mat3_multiply(rz, mat3_multiply(ry, rx));
}

// The legacy calibration tool emits axis_rotation (IMU -> camera_imu_link)
// plus optical_rpy_rad; R_optical_imu = R_link_optical^T * axis_rotation.
bool derive_r_optical_imu(
  const YAML::Node & axis_node, const YAML::Node & rpy_node, Mat3 & out)
{
  Mat3 axis_rotation = mat3_identity();
  if (!parse_matrix(axis_node, axis_rotation) || !mat3_is_rotation(axis_rotation)) {
    return false;
  }
  double rpy[3] = {0.0, 0.0, 0.0};
  for (size_t i = 0; i < 3; ++i) {
    if (!sequence_number(rpy_node, i, rpy[i])) {
      return false;
    }
  }
  const Mat3 link_optical = rpy_to_matrix(rpy[0], rpy[1], rpy[2]);
  const Mat3 result = mat3_multiply(mat3_transpose(link_optical), axis_rotation);
  if (!mat3_is_rotation(result)) {
    return false;
  }
  out = result;
  return true;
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

EisCalibrationLoad parse_eis_calibration_text(const std::string & text)
{
  EisCalibrationLoad load;
  load.file_loaded = true;
  if (text.size() > kMaxCalibrationBytes) {
    load.error = "calibration document is too large";
    return load;
  }
  YAML::Node root;
  try {
    root = YAML::Load(text);
  } catch (const YAML::Exception & e) {
    load.error = std::string("calibration parse error: ") + e.what();
    return load;
  }
  if (!root || !root.IsMap()) {
    load.error = "calibration document must be a mapping";
    return load;
  }

  YAML::Node version_node = map_child(root, "calibration_version");
  std::string version;
  if (string_value(version_node, version) && !version.empty()) {
    load.calibration.version = version;
    load.version = version;
  } else {
    add_missing(load.missing_fields, "calibration_version");
  }

  YAML::Node camera = map_child(root, "camera");
  YAML::Node measured = map_child(root, "measured");
  YAML::Node legacy_cal = map_child(measured, "calibration");
  if (!node_valid(camera) && !node_valid(legacy_cal)) {
    add_missing(load.missing_fields, "measured.calibration");
    load.complete = false;
    return load;
  }
  YAML::Node legacy_cam = map_child(legacy_cal, "camera_intrinsics");

  Mat3 k_matrix = mat3_identity();
  YAML::Node k_node = pick(map_child(camera, "K"), map_child(legacy_cam, "K"));
  if (parse_matrix(k_node, k_matrix) &&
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
  YAML::Node d_node = pick(map_child(camera, "D"), map_child(legacy_cam, "D"));
  if (parse_distortion(d_node, d)) {
    for (int i = 0; i < 5; ++i) {
      load.calibration.d[i] = d[i];
    }
  } else {
    add_missing(load.missing_fields, "camera_intrinsics.D");
  }

  double width = 0.0;
  double height = 0.0;
  if (number_value(pick(map_child(camera, "width"), map_child(legacy_cam, "width")), width) &&
    number_value(pick(map_child(camera, "height"), map_child(legacy_cam, "height")), height) &&
    width > 0.0 && height > 0.0)
  {
    load.calibration.source_width = static_cast<uint32_t>(width);
    load.calibration.source_height = static_cast<uint32_t>(height);
  }
  double stabilized_width = 0.0;
  double stabilized_height = 0.0;
  if (number_value(
      pick(
        map_child(camera, "stabilized_width"),
        map_child(legacy_cam, "stabilized_width")), stabilized_width) &&
    number_value(
      pick(
        map_child(camera, "stabilized_height"),
        map_child(legacy_cam, "stabilized_height")), stabilized_height) &&
    stabilized_width > 0.0 && stabilized_height > 0.0)
  {
    load.calibration.stabilized_width = static_cast<uint32_t>(stabilized_width);
    load.calibration.stabilized_height = static_cast<uint32_t>(stabilized_height);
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
  YAML::Node k_stab_node = pick(map_child(camera, "K_stab"), map_child(legacy_cal, "K_stab"));
  Mat3 k_stab_inverse;
  if (parse_matrix(k_stab_node, k_stab) &&
    mat3_invert(k_stab, k_stab_inverse) &&
    k_stab[0] > 0.0 && k_stab[4] > 0.0)
  {
    load.calibration.k_stab = k_stab;
  } else {
    add_missing(load.missing_fields, "K_stab");
  }

  YAML::Node camera_imu = map_child(root, "camera_imu");
  YAML::Node legacy_ext = map_child(legacy_cal, "camera_imu_extrinsics");
  YAML::Node imu = map_child(root, "imu");
  Mat3 r_optical_imu = mat3_identity();
  YAML::Node r_node = pick(
    map_child(camera_imu, "R_optical_imu"),
    map_child(legacy_ext, "R_optical_imu"));
  if (parse_matrix(r_node, r_optical_imu) && mat3_is_rotation(r_optical_imu)) {
    load.calibration.r_optical_imu = r_optical_imu;
  } else if (!derive_r_optical_imu(
      pick(map_child(camera_imu, "axis_rotation"), map_child(imu, "axis_rotation")),
      map_child(camera_imu, "optical_rpy_rad"), r_optical_imu))
  {
    add_missing(load.missing_fields, "R_optical_imu");
  } else {
    load.calibration.r_optical_imu = r_optical_imu;
  }

  double time_offset = 0.0;
  YAML::Node time_offset_node = pick(
    pick(
      map_child(camera_imu, "time_offset_sec"),
      map_child(camera_imu, "sync_time_offset_sec")),
    map_child(legacy_cal, "time_offset_sec"));
  if (number_value(time_offset_node, time_offset)) {
    load.calibration.time_offset_sec = time_offset;
  } else {
    add_missing(load.missing_fields, "time_offset_sec");
  }

  YAML::Node timing = map_child(root, "timing");
  double readout_ms = 0.0;
  YAML::Node readout_node = pick(
    map_child(timing, "readout_time_ms"),
    map_child(legacy_cal, "readout_time_ms"));
  if (number_value(readout_node, readout_ms) && readout_ms > 0.0 && readout_ms < 1000.0) {
    load.calibration.readout_time_ms = readout_ms;
  } else {
    add_missing(load.missing_fields, "readout_time_ms");
  }

  YAML::Node direction_node = pick(
    map_child(timing, "readout_direction"),
    map_child(legacy_cal, "readout_direction"));
  std::string direction;
  if (string_value(direction_node, direction) && !normalize_direction(direction).empty()) {
    load.calibration.readout_direction = normalize_direction(direction);
  } else {
    add_missing(load.missing_fields, "readout_direction");
  }

  bool exposure_available = false;
  YAML::Node exposure_available_node = pick(
    map_child(timing, "exposure_time_available"),
    map_child(legacy_cal, "exposure_time_available"));
  if (node_valid(exposure_available_node) && exposure_available_node.IsScalar()) {
    try {
      exposure_available = exposure_available_node.as<bool>();
    } catch (const YAML::Exception &) {
      exposure_available = false;
    }
  } else {
    YAML::Node exposure_path_node = pick(
      map_child(timing, "exposure_time_path"),
      map_child(legacy_cal, "exposure_time_path"));
    std::string exposure_path;
    if (string_value(exposure_path_node, exposure_path) &&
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

  YAML::Node gyro_node = map_child(imu, "gyro_bias_dps");
  if (!node_valid(gyro_node)) {
    YAML::Node legacy_bias = map_child(legacy_cal, "imu_bias");
    YAML::Node legacy_gyro = map_child(legacy_bias, "gyro_dps");
    if (node_valid(legacy_gyro)) {
      gyro_node = legacy_gyro;
    }
  }
  double bx = 0.0;
  double by = 0.0;
  double bz = 0.0;
  bool gyro_ok = false;
  if (node_valid(gyro_node)) {
    if (gyro_node.IsMap()) {
      gyro_ok =
        number_value(map_child(gyro_node, "x"), bx) &&
        number_value(map_child(gyro_node, "y"), by) &&
        number_value(map_child(gyro_node, "z"), bz);
    } else if (gyro_node.IsSequence() && gyro_node.size() == 3) {
      gyro_ok =
        sequence_number(gyro_node, 0, bx) &&
        sequence_number(gyro_node, 1, by) &&
        sequence_number(gyro_node, 2, bz);
    }
  }
  if (gyro_ok) {
    load.calibration.gyro_bias_dps[0] = bx;
    load.calibration.gyro_bias_dps[1] = by;
    load.calibration.gyro_bias_dps[2] = bz;
  } else {
    add_missing(load.missing_fields, "imu_bias.gyro_dps");
  }

  YAML::Node eis = map_child(root, "eis");
  double lookahead = 0.0;
  YAML::Node lookahead_node = pick(
    map_child(eis, "lookahead_frames"),
    map_child(legacy_cal, "lookahead_frames"));
  if (number_value(lookahead_node, lookahead) && lookahead >= 0.0) {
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
  load = parse_eis_calibration_text(buffer.str());
  load.file_loaded = true;
  return load;
}
}  // namespace robot_webrtc::av
