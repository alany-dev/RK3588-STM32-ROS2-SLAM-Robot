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

#include <array>
#include <cstdint>

namespace robot_webrtc::av
{
// Row-major 3x3 matrix.  Used for rotations, camera intrinsics and the
// per-row output-pixel -> source-ray matrices consumed by the GPU warp.
using Mat3 = std::array<double, 9>;
using Quat = std::array<double, 4>;  // x, y, z, w

Mat3 mat3_identity();
Mat3 mat3_multiply(const Mat3 & a, const Mat3 & b);
Mat3 mat3_transpose(const Mat3 & a);
Mat3 mat3_from_floats(const float * values);
void mat3_to_floats(const Mat3 & matrix, float * values);
void mat3_vec(const Mat3 & matrix, const double in[3], double out[3]);
bool mat3_invert(const Mat3 & input, Mat3 & inverse);
// rotation vector (axis * angle, radians) -> rotation matrix (Rodrigues).
Mat3 mat3_exp_rotation(const double omega_rad[3], double dt_s);
void mat3_orthonormalize(Mat3 & matrix);

Quat quat_from_mat3(const Mat3 & matrix);
Mat3 mat3_from_quat(const Quat & q);
Quat quat_slerp(const Quat & a, const Quat & b, double alpha);

struct CameraIntrinsics
{
  double fx = 0.0;
  double fy = 0.0;
  double cx = 0.0;
  double cy = 0.0;
  double k1 = 0.0;
  double k2 = 0.0;
  double p1 = 0.0;
  double p2 = 0.0;
  double k3 = 0.0;
};

// Projects a ray in normalized camera coordinates through the plumb_bob
// distortion model (k1, k2, p1, p2, k3) and the intrinsics to pixel
// coordinates with the origin at the top-left corner.
bool project_distorted_pixel(
  const CameraIntrinsics & intrinsics, const double ray[3], double & pixel_x,
  double & pixel_y);

// Builds the 3x3 intrinsics matrix [fx 0 cx; 0 fy cy; 0 0 1].
Mat3 intrinsics_matrix(const CameraIntrinsics & intrinsics);

// Validates finite numbers and that the matrix has a non-zero determinant.
bool mat3_is_finite(const Mat3 & matrix);
bool mat3_is_rotation(const Mat3 & matrix);
}  // namespace robot_webrtc::av
