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
#include <gtest/gtest.h>

#include <filesystem>
#include <string>

#include "eis_test_support.hpp"
#include "robot_webrtc/av/eis/eis_calibration.hpp"

namespace
{
using robot_webrtc::av::load_eis_calibration_file;
using robot_webrtc::av::parse_eis_calibration_text;

bool has_missing(
  const robot_webrtc::av::EisCalibrationLoad & load, const std::string & field)
{
  for (const auto & item : load.missing_fields) {
    if (item == field) {
      return true;
    }
  }
  return false;
}

TEST(EisCalibration, LoadsCompleteRecord)
{
  const auto load = parse_eis_calibration_text(
    robot_webrtc::av::test::complete_calibration_json("calib-v2"));
  EXPECT_TRUE(load.file_loaded);
  EXPECT_TRUE(load.complete) << load.error;
  EXPECT_TRUE(load.error.empty());
  EXPECT_EQ(load.calibration.version, "calib-v2");
  EXPECT_EQ(load.calibration.source_width, 1920u);
  EXPECT_EQ(load.calibration.source_height, 1080u);
  EXPECT_EQ(load.calibration.stabilized_width, 1536u);
  EXPECT_EQ(load.calibration.stabilized_height, 864u);
  EXPECT_DOUBLE_EQ(load.calibration.fx, 1000.0);
  EXPECT_DOUBLE_EQ(load.calibration.cx, 960.0);
  EXPECT_DOUBLE_EQ(load.calibration.k_stab[2], 768.0);
  EXPECT_DOUBLE_EQ(load.calibration.readout_time_ms, 8.0);
  EXPECT_TRUE(load.calibration.readout_top_to_bottom());
  EXPECT_TRUE(load.calibration.exposure_time_available);
}

TEST(EisCalibration, CurrentBoardRecordBypassesWithMissingFields)
{
  const std::filesystem::path source_root(ROBOT_WEBRTC_SOURCE_ROOT);
  const std::filesystem::path record_relative =
    "tools/webrtc/media/eis_calibration_record.json";
  std::filesystem::path file_path = source_root / "../../.." / record_relative;
  if (!std::filesystem::exists(file_path)) {
    file_path = source_root / "../.." / record_relative;
  }
  const auto load = load_eis_calibration_file(file_path.string());
  ASSERT_TRUE(load.file_loaded);
  EXPECT_FALSE(load.complete);
  EXPECT_FALSE(load.calibration.version.empty());
  EXPECT_TRUE(has_missing(load, "camera_intrinsics.K"));
  EXPECT_TRUE(has_missing(load, "camera_intrinsics.D"));
  EXPECT_TRUE(has_missing(load, "K_stab"));
  EXPECT_TRUE(has_missing(load, "R_optical_imu"));
  EXPECT_TRUE(has_missing(load, "time_offset_sec"));
  EXPECT_TRUE(has_missing(load, "readout_time_ms"));
  EXPECT_TRUE(has_missing(load, "readout_direction"));
  EXPECT_TRUE(has_missing(load, "per_frame_exposure_time"));
}

TEST(EisCalibration, MissingFileAndMalformedJsonAreInvalid)
{
  const auto missing = load_eis_calibration_file("/tmp/does-not-exist-eis.json");
  EXPECT_FALSE(missing.file_loaded);
  EXPECT_FALSE(missing.complete);
  EXPECT_FALSE(missing.error.empty());

  const auto malformed = parse_eis_calibration_text("{not json");
  EXPECT_TRUE(malformed.file_loaded);
  EXPECT_FALSE(malformed.complete);
  EXPECT_FALSE(malformed.error.empty());
}

TEST(EisCalibration, RejectsNonRotationExtrinsicsAndMissingExposure)
{
  std::string json = robot_webrtc::av::test::complete_calibration_json();
  const std::string eye = "[1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]";
  const size_t pos = json.find(eye);
  ASSERT_NE(pos, std::string::npos);
  json.replace(pos, eye.size(), "[2.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]");
  json.replace(
    json.find("\"exposure_time_available\": true"),
    std::string("\"exposure_time_available\": true").size(),
    "\"exposure_time_available\": false");
  const auto load = parse_eis_calibration_text(json);
  EXPECT_FALSE(load.complete);
  EXPECT_TRUE(has_missing(load, "R_optical_imu"));
  EXPECT_TRUE(has_missing(load, "per_frame_exposure_time"));
}

TEST(EisCalibration, LoadsFromTemporaryFile)
{
  const std::string path = robot_webrtc::av::test::write_temp_file(
    robot_webrtc::av::test::complete_calibration_json("file-calib"));
  ASSERT_FALSE(path.empty());
  const auto load = load_eis_calibration_file(path);
  EXPECT_TRUE(load.file_loaded);
  EXPECT_TRUE(load.complete);
  EXPECT_EQ(load.calibration.version, "file-calib");
}

TEST(EisCalibration, LoadsRobotCalibrationV1Yaml)
{
  const std::string yaml =
    "schema_version: robot-calibration-v1\n"
    "calibration_version: \"yaml-calib-v3\"\n"
    "camera:\n"
    "  width: 1920\n"
    "  height: 1080\n"
    "  stabilized_width: 1536\n"
    "  stabilized_height: 864\n"
    "  K: [1000.0, 0.0, 960.0, 0.0, 1000.0, 540.0, 0.0, 0.0, 1.0]\n"
    "  D: [0.01, -0.02, 0.0, 0.0, 0.0]\n"
    "  K_stab: [1000.0, 0.0, 768.0, 0.0, 1000.0, 432.0, 0.0, 0.0, 1.0]\n"
    "camera_imu:\n"
    "  R_optical_imu: [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]\n"
    "  time_offset_sec: 0.012\n"
    "imu:\n"
    "  gyro_bias_dps: [1.5, -2.5, 0.25]\n"
    "timing:\n"
    "  readout_time_ms: 8.0\n"
    "  readout_direction: top_to_bottom\n"
    "  exposure_time_available: true\n"
    "eis:\n"
    "  lookahead_frames: 0\n";
  const auto load = parse_eis_calibration_text(yaml);
  EXPECT_TRUE(load.file_loaded);
  EXPECT_TRUE(load.complete) << load.error;
  EXPECT_EQ(load.calibration.version, "yaml-calib-v3");
  EXPECT_DOUBLE_EQ(load.calibration.fx, 1000.0);
  EXPECT_DOUBLE_EQ(load.calibration.d[1], -0.02);
  EXPECT_DOUBLE_EQ(load.calibration.time_offset_sec, 0.012);
  EXPECT_DOUBLE_EQ(load.calibration.gyro_bias_dps[0], 1.5);
  EXPECT_DOUBLE_EQ(load.calibration.gyro_bias_dps[1], -2.5);
  EXPECT_DOUBLE_EQ(load.calibration.gyro_bias_dps[2], 0.25);
  EXPECT_TRUE(load.calibration.exposure_time_available);
}

TEST(EisCalibration, DerivesExtrinsicsAndAcceptsSyncOffsetAlias)
{
  const std::string yaml =
    "schema_version: robot-calibration-v1\n"
    "calibration_version: \"axis-calib-v1\"\n"
    "camera:\n"
    "  width: 1920\n"
    "  height: 1080\n"
    "  stabilized_width: 1536\n"
    "  stabilized_height: 864\n"
    "  K: [1000.0, 0.0, 960.0, 0.0, 1000.0, 540.0, 0.0, 0.0, 1.0]\n"
    "  D: [0.0, 0.0, 0.0, 0.0, 0.0]\n"
    "  K_stab: [1000.0, 0.0, 768.0, 0.0, 1000.0, 432.0, 0.0, 0.0, 1.0]\n"
    "camera_imu:\n"
    "  sync_time_offset_sec: 0.012\n"
    "  optical_rpy_rad: [-1.5707963267948966, 0.0, -1.5707963267948966]\n"
    "imu:\n"
    "  gyro_bias_dps: [1.0, 2.0, 3.0]\n"
    "  axis_rotation: [0.0, 0.0, 1.0, 0.0, 1.0, 0.0, -1.0, 0.0, 0.0]\n"
    "timing:\n"
    "  readout_time_ms: 8.0\n"
    "  readout_direction: top_to_bottom\n"
    "  exposure_time_available: true\n"
    "eis:\n"
    "  lookahead_frames: 0\n";
  const auto load = parse_eis_calibration_text(yaml);
  EXPECT_TRUE(load.file_loaded);
  EXPECT_TRUE(load.complete) << load.error;
  EXPECT_DOUBLE_EQ(load.calibration.time_offset_sec, 0.012);
  EXPECT_TRUE(robot_webrtc::av::mat3_is_rotation(load.calibration.r_optical_imu));
}

TEST(EisCalibration, IncompleteYamlReportsMissingFields)
{
  const std::string yaml =
    "schema_version: robot-calibration-v1\n"
    "calibration_version: \"yaml-calib-incomplete\"\n"
    "camera:\n"
    "  width: 1920\n"
    "  height: 1080\n"
    "  stabilized_width: 1536\n"
    "  stabilized_height: 864\n"
    "timing:\n"
    "  exposure_time_path: unavailable to unprivileged AV user\n";
  const auto load = parse_eis_calibration_text(yaml);
  EXPECT_TRUE(load.file_loaded);
  EXPECT_FALSE(load.complete);
  EXPECT_EQ(load.version, "yaml-calib-incomplete");
  EXPECT_TRUE(has_missing(load, "camera_intrinsics.K"));
  EXPECT_TRUE(has_missing(load, "camera_intrinsics.D"));
  EXPECT_TRUE(has_missing(load, "K_stab"));
  EXPECT_TRUE(has_missing(load, "R_optical_imu"));
  EXPECT_TRUE(has_missing(load, "time_offset_sec"));
  EXPECT_TRUE(has_missing(load, "readout_time_ms"));
  EXPECT_TRUE(has_missing(load, "readout_direction"));
  EXPECT_TRUE(has_missing(load, "per_frame_exposure_time"));
  EXPECT_TRUE(has_missing(load, "imu_bias.gyro_dps"));
}
}  // namespace
