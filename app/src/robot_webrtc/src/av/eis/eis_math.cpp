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
#include "robot_webrtc/av/eis/eis_math.hpp"

#include <algorithm>
#include <cmath>

namespace robot_webrtc::av
{
namespace
{
bool finite3(double a, double b, double c)
{
  return std::isfinite(a) && std::isfinite(b) && std::isfinite(c);
}

double determinant3(const Mat3 & m)
{
  return m[0] * (m[4] * m[8] - m[5] * m[7]) -
         m[1] * (m[3] * m[8] - m[5] * m[6]) +
         m[2] * (m[3] * m[7] - m[4] * m[6]);
}
}  // namespace

Mat3 mat3_identity()
{
  return Mat3{1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
}

Mat3 mat3_multiply(const Mat3 & a, const Mat3 & b)
{
  Mat3 c{};
  for (int row = 0; row < 3; ++row) {
    for (int col = 0; col < 3; ++col) {
      double sum = 0.0;
      for (int k = 0; k < 3; ++k) {
        sum += a[row * 3 + k] * b[k * 3 + col];
      }
      c[row * 3 + col] = sum;
    }
  }
  return c;
}

Mat3 mat3_transpose(const Mat3 & a)
{
  return Mat3{a[0], a[3], a[6], a[1], a[4], a[7], a[2], a[5], a[8]};
}

Mat3 mat3_from_floats(const float * values)
{
  Mat3 m{};
  for (int i = 0; i < 9; ++i) {
    m[i] = static_cast<double>(values[i]);
  }
  return m;
}

void mat3_to_floats(const Mat3 & matrix, float * values)
{
  for (int i = 0; i < 9; ++i) {
    values[i] = static_cast<float>(matrix[i]);
  }
}

void mat3_vec(const Mat3 & matrix, const double in[3], double out[3])
{
  double result[3];
  for (int row = 0; row < 3; ++row) {
    result[row] = matrix[row * 3] * in[0] +
      matrix[row * 3 + 1] * in[1] +
      matrix[row * 3 + 2] * in[2];
  }
  out[0] = result[0];
  out[1] = result[1];
  out[2] = result[2];
}

bool mat3_invert(const Mat3 & input, Mat3 & inverse)
{
  if (!mat3_is_finite(input)) {
    return false;
  }
  const double det = determinant3(input);
  if (!std::isfinite(det) || std::fabs(det) < 1e-12) {
    return false;
  }
  const double inv_det = 1.0 / det;
  inverse[0] = (input[4] * input[8] - input[5] * input[7]) * inv_det;
  inverse[1] = (input[2] * input[7] - input[1] * input[8]) * inv_det;
  inverse[2] = (input[1] * input[5] - input[2] * input[4]) * inv_det;
  inverse[3] = (input[5] * input[6] - input[3] * input[8]) * inv_det;
  inverse[4] = (input[0] * input[8] - input[2] * input[6]) * inv_det;
  inverse[5] = (input[2] * input[3] - input[0] * input[5]) * inv_det;
  inverse[6] = (input[3] * input[7] - input[4] * input[6]) * inv_det;
  inverse[7] = (input[1] * input[6] - input[0] * input[7]) * inv_det;
  inverse[8] = (input[0] * input[4] - input[1] * input[3]) * inv_det;
  return true;
}

Mat3 mat3_exp_rotation(const double omega_rad[3], double dt_s)
{
  const double v[3] = {omega_rad[0] * dt_s, omega_rad[1] * dt_s, omega_rad[2] * dt_s};
  const double theta = std::sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
  Mat3 result = mat3_identity();
  if (theta < 1e-12) {
    result[1] = -v[2];
    result[2] = v[1];
    result[3] = v[2];
    result[5] = -v[0];
    result[6] = -v[1];
    result[7] = v[0];
    return result;
  }
  const double axis[3] = {v[0] / theta, v[1] / theta, v[2] / theta};
  const double c = std::cos(theta);
  const double s = std::sin(theta);
  const double t = 1.0 - c;
  result[0] = t * axis[0] * axis[0] + c;
  result[1] = t * axis[0] * axis[1] - s * axis[2];
  result[2] = t * axis[0] * axis[2] + s * axis[1];
  result[3] = t * axis[1] * axis[0] + s * axis[2];
  result[4] = t * axis[1] * axis[1] + c;
  result[5] = t * axis[1] * axis[2] - s * axis[0];
  result[6] = t * axis[2] * axis[0] - s * axis[1];
  result[7] = t * axis[2] * axis[1] + s * axis[0];
  result[8] = t * axis[2] * axis[2] + c;
  return result;
}

void mat3_orthonormalize(Mat3 & m)
{
  double col0[3] = {m[0], m[3], m[6]};
  double col1[3] = {m[1], m[4], m[7]};
  double norm0 = std::sqrt(col0[0] * col0[0] + col0[1] * col0[1] + col0[2] * col0[2]);
  if (norm0 < 1e-12) {
    m = mat3_identity();
    return;
  }
  for (int i = 0; i < 3; ++i) {
    col0[i] /= norm0;
  }
  const double dot = col0[0] * col1[0] + col0[1] * col1[1] + col0[2] * col1[2];
  for (int i = 0; i < 3; ++i) {
    col1[i] -= dot * col0[i];
  }
  double norm1 = std::sqrt(col1[0] * col1[0] + col1[1] * col1[1] + col1[2] * col1[2]);
  if (norm1 < 1e-12) {
    m = mat3_identity();
    return;
  }
  for (int i = 0; i < 3; ++i) {
    col1[i] /= norm1;
  }
  double col2[3] = {
    col0[1] * col1[2] - col0[2] * col1[1],
    col0[2] * col1[0] - col0[0] * col1[2],
    col0[0] * col1[1] - col0[1] * col1[0],
  };
  for (int row = 0; row < 3; ++row) {
    m[row * 3] = col0[row];
    m[row * 3 + 1] = col1[row];
    m[row * 3 + 2] = col2[row];
  }
}

Quat quat_from_mat3(const Mat3 & m)
{
  Quat q{};
  const double trace = m[0] + m[4] + m[8];
  if (trace > 0.0) {
    const double s = std::sqrt(trace + 1.0) * 2.0;
    q[3] = 0.25 * s;
    q[0] = (m[7] - m[5]) / s;
    q[1] = (m[2] - m[6]) / s;
    q[2] = (m[3] - m[1]) / s;
  } else if (m[0] > m[4] && m[0] > m[8]) {
    const double s = std::sqrt(1.0 + m[0] - m[4] - m[8]) * 2.0;
    q[3] = (m[7] - m[5]) / s;
    q[0] = 0.25 * s;
    q[1] = (m[1] + m[3]) / s;
    q[2] = (m[2] + m[6]) / s;
  } else if (m[4] > m[8]) {
    const double s = std::sqrt(1.0 + m[4] - m[0] - m[8]) * 2.0;
    q[3] = (m[2] - m[6]) / s;
    q[0] = (m[1] + m[3]) / s;
    q[1] = 0.25 * s;
    q[2] = (m[5] + m[7]) / s;
  } else {
    const double s = std::sqrt(1.0 + m[8] - m[0] - m[4]) * 2.0;
    q[3] = (m[3] - m[1]) / s;
    q[0] = (m[2] + m[6]) / s;
    q[1] = (m[5] + m[7]) / s;
    q[2] = 0.25 * s;
  }
  const double norm = std::sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
  if (norm > 1e-12) {
    for (double & value : q) {
      value /= norm;
    }
  } else {
    q = Quat{0.0, 0.0, 0.0, 1.0};
  }
  return q;
}

Mat3 mat3_from_quat(const Quat & q)
{
  Mat3 m = mat3_identity();
  const double x = q[0];
  const double y = q[1];
  const double z = q[2];
  const double w = q[3];
  m[0] = 1.0 - 2.0 * (y * y + z * z);
  m[1] = 2.0 * (x * y - z * w);
  m[2] = 2.0 * (x * z + y * w);
  m[3] = 2.0 * (x * y + z * w);
  m[4] = 1.0 - 2.0 * (x * x + z * z);
  m[5] = 2.0 * (y * z - x * w);
  m[6] = 2.0 * (x * z - y * w);
  m[7] = 2.0 * (y * z + x * w);
  m[8] = 1.0 - 2.0 * (x * x + y * y);
  return m;
}

Quat quat_slerp(const Quat & a, const Quat & b, double alpha)
{
  double dot = a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3];
  Quat end = b;
  if (dot < 0.0) {
    dot = -dot;
    for (double & value : end) {
      value = -value;
    }
  }
  if (dot > 0.9995) {
    Quat result{};
    const double norm_a = std::sqrt(
      a[0] * a[0] + a[1] * a[1] + a[2] * a[2] + a[3] * a[3]);
    const double norm_b = std::sqrt(
      end[0] * end[0] + end[1] * end[1] + end[2] * end[2] + end[3] * end[3]);
    for (int i = 0; i < 4; ++i) {
      const double na = norm_a > 1e-12 ? a[i] / norm_a : a[i];
      const double nb = norm_b > 1e-12 ? end[i] / norm_b : end[i];
      result[i] = na + alpha * (nb - na);
    }
    const double norm = std::sqrt(
      result[0] * result[0] + result[1] * result[1] +
      result[2] * result[2] + result[3] * result[3]);
    if (norm > 1e-12) {
      for (double & value : result) {
        value /= norm;
      }
    }
    return result;
  }
  const double theta_0 = std::acos(std::clamp(dot, -1.0, 1.0));
  const double sin_theta_0 = std::sin(theta_0);
  const double theta = theta_0 * alpha;
  const double sin_theta = std::sin(theta);
  const double s0 = std::cos(theta) - dot * sin_theta / sin_theta_0;
  const double s1 = sin_theta / sin_theta_0;
  Quat result{};
  for (int i = 0; i < 4; ++i) {
    result[i] = s0 * a[i] + s1 * end[i];
  }
  return result;
}

bool project_distorted_pixel(
  const CameraIntrinsics & intrinsics, const double ray[3], double & pixel_x,
  double & pixel_y)
{
  if (!finite3(ray[0], ray[1], ray[2]) || std::fabs(ray[2]) < 1e-12) {
    return false;
  }
  const double x = ray[0] / ray[2];
  const double y = ray[1] / ray[2];
  const double r2 = x * x + y * y;
  const double r4 = r2 * r2;
  const double r6 = r4 * r2;
  const double radial =
    1.0 + intrinsics.k1 * r2 + intrinsics.k2 * r4 + intrinsics.k3 * r6;
  const double xd = x * radial + 2.0 * intrinsics.p1 * x * y +
    intrinsics.p2 * (r2 + 2.0 * x * x);
  const double yd = y * radial +
    intrinsics.p1 * (r2 + 2.0 * y * y) + 2.0 * intrinsics.p2 * x * y;
  pixel_x = intrinsics.fx * xd + intrinsics.cx;
  pixel_y = intrinsics.fy * yd + intrinsics.cy;
  return std::isfinite(pixel_x) && std::isfinite(pixel_y);
}

Mat3 intrinsics_matrix(const CameraIntrinsics & intrinsics)
{
  return Mat3{
    intrinsics.fx, 0.0, intrinsics.cx,
    0.0, intrinsics.fy, intrinsics.cy,
    0.0, 0.0, 1.0};
}

bool mat3_is_finite(const Mat3 & matrix)
{
  for (double value : matrix) {
    if (!std::isfinite(value)) {
      return false;
    }
  }
  return true;
}

bool mat3_is_rotation(const Mat3 & matrix)
{
  if (!mat3_is_finite(matrix)) {
    return false;
  }
  const double det = determinant3(matrix);
  if (std::fabs(det - 1.0) > 1e-3) {
    return false;
  }
  const Mat3 product = mat3_multiply(matrix, mat3_transpose(matrix));
  for (int i = 0; i < 9; ++i) {
    if (std::fabs(product[i] - (i % 4 == 0 ? 1.0 : 0.0)) > 1e-3) {
      return false;
    }
  }
  return true;
}
}  // namespace robot_webrtc::av
