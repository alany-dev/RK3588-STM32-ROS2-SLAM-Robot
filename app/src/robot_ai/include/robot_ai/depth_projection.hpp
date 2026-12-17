#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <string>
#include <vector>

#include <opencv2/calib3d.hpp>
#include <opencv2/core.hpp>

namespace robot_ai {

struct DepthImageView {
  uint32_t width = 0;
  uint32_t height = 0;
  uint32_t step = 0;
  std::string encoding;
  bool is_bigendian = false;
  const uint8_t* data = nullptr;
  size_t data_size = 0;
};

struct Point3f {
  float x;
  float y;
  float z;
};

inline bool synchronized_registered_depth(
    bool enabled, const std::string& detection_frame, const std::string& color_frame,
    const std::string& depth_frame, const std::string& camera_info_frame,
    int64_t detection_stamp_ns, int64_t color_stamp_ns,
    int64_t depth_stamp_ns, int64_t camera_info_stamp_ns,
    uint32_t color_width, uint32_t color_height,
    uint32_t depth_width, uint32_t depth_height,
    uint32_t camera_info_width, uint32_t camera_info_height,
    double max_delta_sec) {
  if (!enabled || detection_frame.empty() || color_frame.empty() || depth_frame.empty() ||
      camera_info_frame.empty() || detection_frame != color_frame ||
      color_frame != depth_frame || depth_frame != camera_info_frame ||
      detection_stamp_ns <= 0 || color_stamp_ns <= 0 || depth_stamp_ns <= 0 ||
      camera_info_stamp_ns <= 0 || color_width == 0 || color_height == 0 ||
      color_width != depth_width || color_height != depth_height ||
      depth_width != camera_info_width || depth_height != camera_info_height ||
      !std::isfinite(max_delta_sec) || max_delta_sec < 0.0) {
    return false;
  }
  const long double max_delta_ns = static_cast<long double>(max_delta_sec) * 1.0e9L;
  const auto within_window = [detection_stamp_ns, max_delta_ns](int64_t stamp_ns) {
    return std::abs(static_cast<long double>(detection_stamp_ns) - stamp_ns) <= max_delta_ns;
  };
  return within_window(color_stamp_ns) && within_window(depth_stamp_ns) &&
         within_window(camera_info_stamp_ns);
}

inline bool valid_depth_layout(const DepthImageView& image) {
  if ((image.encoding != "16UC1" && image.encoding != "mono16") ||
      image.width == 0 || image.height == 0 || image.data == nullptr ||
      image.width > static_cast<uint32_t>(std::numeric_limits<int>::max()) ||
      image.height > static_cast<uint32_t>(std::numeric_limits<int>::max()) ||
      image.width > std::numeric_limits<uint32_t>::max() / 2) {
    return false;
  }
  const uint32_t row_bytes = image.width * 2;
  if (image.step < row_bytes || image.height > image.data_size / image.step) {
    return false;
  }
  const size_t last_row_offset = static_cast<size_t>(image.height - 1) * image.step;
  return last_row_offset <= image.data_size &&
         image.data_size - last_row_offset >= row_bytes;
}

inline bool read_depth_meters(const DepthImageView& image, uint32_t u, uint32_t v,
                              float* depth_meters) {
  if (!depth_meters || !valid_depth_layout(image) || u >= image.width || v >= image.height) {
    return false;
  }
  const size_t offset = static_cast<size_t>(v) * image.step + static_cast<size_t>(u) * 2;
  if (offset > image.data_size || image.data_size - offset < 2) {
    return false;
  }
  const uint16_t first = image.data[offset];
  const uint16_t second = image.data[offset + 1];
  const uint16_t raw = image.is_bigendian
    ? static_cast<uint16_t>((first << 8) | second)
    : static_cast<uint16_t>(first | (second << 8));
  if (raw == 0 || raw >= 10000) {
    return false;
  }
  *depth_meters = raw * 0.001f;
  return true;
}

inline bool median_depth_in_window(const DepthImageView& image, int center_u, int center_v,
                                   float* depth_meters) {
  if (!depth_meters || !valid_depth_layout(image) || center_u < 0 || center_v < 0 ||
      center_u >= static_cast<int>(image.width) || center_v >= static_cast<int>(image.height)) {
    return false;
  }
  std::vector<float> samples;
  for (int dv = -2; dv <= 2; ++dv) {
    for (int du = -2; du <= 2; ++du) {
      const int u = center_u + du;
      const int v = center_v + dv;
      if (u < 0 || v < 0 || u >= static_cast<int>(image.width) ||
          v >= static_cast<int>(image.height)) {
        continue;
      }
      float sample = 0.0f;
      if (read_depth_meters(image, static_cast<uint32_t>(u), static_cast<uint32_t>(v), &sample)) {
        samples.push_back(sample);
      }
    }
  }
  if (samples.empty()) {
    return false;
  }
  const auto middle = samples.begin() + samples.size() / 2;
  std::nth_element(samples.begin(), middle, samples.end());
  *depth_meters = *middle;
  return true;
}

inline bool project_pixel(double u, double v, float depth_meters,
                          const std::array<double, 9>& camera_matrix,
                          const std::vector<double>& distortion,
                          const std::string& distortion_model, Point3f* point) {
  if (!point || !std::isfinite(u) || !std::isfinite(v) ||
      !std::isfinite(depth_meters) || depth_meters <= 0.0f ||
      !std::all_of(camera_matrix.begin(), camera_matrix.end(),
                   [](double value) { return std::isfinite(value); }) ||
      camera_matrix[0] <= 0.0 || camera_matrix[4] <= 0.0 ||
      std::abs(camera_matrix[1]) > 1e-9 || std::abs(camera_matrix[3]) > 1e-9 ||
      std::abs(camera_matrix[6]) > 1e-9 || std::abs(camera_matrix[7]) > 1e-9 ||
      std::abs(camera_matrix[8] - 1.0) > 1e-9) {
    return false;
  }
  if (distortion_model != "plumb_bob" &&
      distortion_model != "rational_polynomial" && distortion_model != "equidistant") {
    return false;
  }
  for (double coefficient : distortion) {
    if (!std::isfinite(coefficient)) {
      return false;
    }
  }

  const cv::Matx33d k(camera_matrix[0], camera_matrix[1], camera_matrix[2],
                      camera_matrix[3], camera_matrix[4], camera_matrix[5],
                      camera_matrix[6], camera_matrix[7], camera_matrix[8]);
  const cv::Mat d(distortion, true);
  const std::vector<cv::Point2d> input{{u, v}};
  std::vector<cv::Point2d> normalized;
  try {
    if (distortion_model == "equidistant" && !distortion.empty()) {
      cv::fisheye::undistortPoints(input, normalized, k, d);
    } else {
      cv::undistortPoints(input, normalized, k, d);
    }
  } catch (const cv::Exception&) {
    return false;
  }
  if (normalized.size() != 1 || !std::isfinite(normalized[0].x) ||
      !std::isfinite(normalized[0].y)) {
    return false;
  }
  point->x = static_cast<float>(normalized[0].x * depth_meters);
  point->y = static_cast<float>(normalized[0].y * depth_meters);
  point->z = depth_meters;
  return std::isfinite(point->x) && std::isfinite(point->y);
}

}  // namespace robot_ai
