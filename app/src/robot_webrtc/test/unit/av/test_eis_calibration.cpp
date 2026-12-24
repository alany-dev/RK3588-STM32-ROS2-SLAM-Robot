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

#include <string>

#include "eis_test_support.hpp"
#include "robot_webrtc/av/eis/eis_calibration.hpp"

namespace
{
using robot_webrtc::av::load_eis_calibration_file;
using robot_webrtc::av::parse_eis_calibration_json;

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
  const auto load = parse_eis_calibration_json(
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
  std::string file_path = __FILE__;
  const std::string marker = "/app/src/robot_webrtc/";
  const size_t split = file_path.find(marker);
  ASSERT_NE(split, std::string::npos);
  file_path = file_path.substr(0, split) +
    "/tools/webrtc/media/eis_calibration_record.json";
  const auto load = load_eis_calibration_file(file_path);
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

  const auto malformed = parse_eis_calibration_json("{not json");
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
  const auto load = parse_eis_calibration_json(json);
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
}  // namespace
