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

#include <cmath>

#include "robot_webrtc/av/eis/eis_math.hpp"

namespace
{
using robot_webrtc::av::Mat3;
using robot_webrtc::av::mat3_exp_rotation;
using robot_webrtc::av::mat3_identity;
using robot_webrtc::av::mat3_invert;
using robot_webrtc::av::mat3_is_rotation;
using robot_webrtc::av::mat3_multiply;
using robot_webrtc::av::mat3_transpose;
using robot_webrtc::av::project_distorted_pixel;
using robot_webrtc::av::CameraIntrinsics;

TEST(EisMath, RodriguesRotationHasDeterminantOne)
{
  const double omega[3] = {0.1, -0.2, 0.3};
  const Mat3 rotation = mat3_exp_rotation(omega, 0.05);
  EXPECT_TRUE(mat3_is_rotation(rotation));
  const Mat3 product = mat3_multiply(rotation, mat3_transpose(rotation));
  for (int i = 0; i < 9; ++i) {
    EXPECT_NEAR(product[i], (i % 4 == 0) ? 1.0 : 0.0, 1e-12);
  }
}

TEST(EisMath, InvertRoundTrips)
{
  const Mat3 k = {1000.0, 0.0, 960.0, 0.0, 1000.0, 540.0, 0.0, 0.0, 1.0};
  Mat3 inverse;
  ASSERT_TRUE(mat3_invert(k, inverse));
  const Mat3 product = mat3_multiply(k, inverse);
  for (int i = 0; i < 9; ++i) {
    EXPECT_NEAR(product[i], (i % 4 == 0) ? 1.0 : 0.0, 1e-9);
  }
  EXPECT_FALSE(mat3_invert(Mat3{1, 2, 3, 4, 5, 6, 7, 8, 9}, inverse));
}

TEST(EisMath, ProjectsDistortedPixel)
{
  CameraIntrinsics intrinsics;
  intrinsics.fx = 1000.0;
  intrinsics.fy = 1000.0;
  intrinsics.cx = 960.0;
  intrinsics.cy = 540.0;
  const double ray[3] = {0.0, 0.0, 1.0};
  double u = 0.0;
  double v = 0.0;
  ASSERT_TRUE(project_distorted_pixel(intrinsics, ray, u, v));
  EXPECT_NEAR(u, 960.0, 1e-9);
  EXPECT_NEAR(v, 540.0, 1e-9);

  intrinsics.k1 = -0.1;
  const double corner[3] = {0.4, 0.3, 1.0};
  ASSERT_TRUE(project_distorted_pixel(intrinsics, corner, u, v));
  const double r2 = 0.4 * 0.4 + 0.3 * 0.3;
  const double radial = 1.0 - 0.1 * r2;
  EXPECT_NEAR(u, 1000.0 * 0.4 * radial + 960.0, 1e-9);
  EXPECT_NEAR(v, 1000.0 * 0.3 * radial + 540.0, 1e-9);
  EXPECT_FALSE(project_distorted_pixel(intrinsics, (const double[]) {0.0, 0.0, 0.0}, u, v));
}

TEST(EisMath, QuaternionSlerpReachesHalfAngle)
{
  const Mat3 identity = mat3_identity();
  const double omega[3] = {0.0, 0.0, 1.0};
  const Mat3 rotation = mat3_exp_rotation(omega, 0.5);
  const auto q0 = robot_webrtc::av::quat_from_mat3(identity);
  const auto q1 = robot_webrtc::av::quat_from_mat3(rotation);
  const Mat3 half = robot_webrtc::av::mat3_from_quat(
    robot_webrtc::av::quat_slerp(q0, q1, 0.5));
  const Mat3 expected = mat3_exp_rotation(omega, 0.25);
  for (int i = 0; i < 9; ++i) {
    EXPECT_NEAR(half[i], expected[i], 1e-9);
  }
}
}  // namespace
