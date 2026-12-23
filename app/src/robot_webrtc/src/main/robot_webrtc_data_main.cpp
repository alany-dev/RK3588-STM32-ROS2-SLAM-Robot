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
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL
// THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
// THE SOFTWARE.

#include <memory>

#include <rclcpp/rclcpp.hpp>

#include "robot_webrtc/common/capabilities/capabilities.hpp"
#include "robot_webrtc/control/node/control_node.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::NodeOptions options;
  if (!robot_webrtc::common::feature_available("libdatachannel")) {
    RCLCPP_ERROR(
      rclcpp::get_logger("robot_webrtc_data"),
      "libdatachannel was not found at build time: the robot cannot accept a "
      "browser DataChannel, so no control path exists");
  }
  RCLCPP_INFO(
    rclcpp::get_logger("robot_webrtc_data"), "optional dependencies: %s",
    robot_webrtc::common::capability_summary().c_str());
  auto node = std::make_shared<robot_webrtc::control::ControlNode>(options);
  rclcpp::spin(node);
  node.reset();
  rclcpp::shutdown();
  return 0;
}
