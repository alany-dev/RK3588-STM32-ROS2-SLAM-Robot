// gimbal_cmd_node.cpp — 云台角度指令转发节点
//
// 作用：把标准的 ROS2 话题映射成 Gazebo 侧 gz.msgs.Double 指令。
// 之所以需要它，是因为 ros_gz_bridge 不能把 std_msgs/Float64 直接映射成
// JointPositionController 需要的 gz.msgs.Double（类型名对不上），
// 且实际部署时这里还要接手柄/上位机的角度指令、限幅、平滑。
//
// 订阅:
//   /gimbal/yaw_angle    std_msgs/Float64   (rad, -π ~ π)
//   /gimbal/pitch_angle  std_msgs/Float64   (rad, -0.785 ~ 0.524)
//
// 发布:
//   /gimbal/yaw_cmd      std_msgs/Float64   (经限幅/平滑后，桥接到 gz)
//   /gimbal/pitch_cmd    std_msgs/Float64
//
// 实机上这个节点换成真实的串口/云台 SDK 驱动，接口保持一致。
#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <stdexcept>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64.hpp>

namespace
{
constexpr double kYawMin = -3.141592654;
constexpr double kYawMax = 3.141592654;
constexpr double kPitchMin = -0.785398163;
constexpr double kPitchMax = 0.523598776;
}  // namespace

class GimbalCmdNode : public rclcpp::Node
{
public:
  explicit GimbalCmdNode(const rclcpp::NodeOptions & opts = rclcpp::NodeOptions())
  : rclcpp::Node("gimbal_cmd", opts)
  {
    rate_limit_ = declare_parameter<double>("rate_limit", 1.5);   // rad/s
    publish_rate_ = declare_parameter<double>("publish_rate", 50.0);
    if (!std::isfinite(rate_limit_) || rate_limit_ < 0.0) {
      throw std::invalid_argument("rate_limit 必须是有限的非负数");
    }
    if (!std::isfinite(publish_rate_) || publish_rate_ <= 0.0) {
      throw std::invalid_argument("publish_rate 必须是有限的正数");
    }

    pub_yaw_ = create_publisher<std_msgs::msg::Float64>("/gimbal/yaw_cmd", 10);
    pub_pitch_ = create_publisher<std_msgs::msg::Float64>("/gimbal/pitch_cmd", 10);

    sub_yaw_ = create_subscription<std_msgs::msg::Float64>(
      "/gimbal/yaw_angle", 10,
      [this](const std_msgs::msg::Float64::SharedPtr msg) {
        if (std::isnan(msg->data)) {
          RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 2000, "忽略 NaN yaw 角度指令");
          return;
        }
        target_yaw_ = clamp(msg->data, kYawMin, kYawMax);
      });
    sub_pitch_ = create_subscription<std_msgs::msg::Float64>(
      "/gimbal/pitch_angle", 10,
      [this](const std_msgs::msg::Float64::SharedPtr msg) {
        if (std::isnan(msg->data)) {
          RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 2000, "忽略 NaN pitch 角度指令");
          return;
        }
        target_pitch_ = clamp(msg->data, kPitchMin, kPitchMax);
      });

    const auto period = std::chrono::duration<double>(1.0 / publish_rate_);
    timer_ = rclcpp::create_timer(
      get_node_base_interface(), get_node_timers_interface(), get_clock(),
      std::chrono::duration_cast<std::chrono::nanoseconds>(period),
      std::bind(&GimbalCmdNode::on_timer, this));

    RCLCPP_INFO(
      get_logger(), "云台指令节点就绪: rate_limit=%.2f rad/s, publish=%.0f Hz",
      rate_limit_, publish_rate_);
  }

private:
  static double clamp(double v, double lo, double hi)
  {
    return v < lo ? lo : (v > hi ? hi : v);
  }

  /// 按最大角速度限幅，避免云台被阶跃指令扯动。
  static double slew(double current, double target, double max_delta)
  {
    const double d = target - current;
    if (std::fabs(d) <= max_delta) return target;
    return current + (d > 0 ? max_delta : -max_delta);
  }

  void on_timer()
  {
    const int64_t now_ns = now().nanoseconds();
    if (!has_last_tick_) {
      last_tick_ns_ = now_ns;
      has_last_tick_ = true;
    }
    const int64_t delta_ns = now_ns - last_tick_ns_;
    last_tick_ns_ = now_ns;
    // 首帧、仿真暂停和时钟回退都不推进角度，只重新建立时间基线。
    const double dt = delta_ns > 0 ? static_cast<double>(delta_ns) * 1e-9 : 0.0;
    const double max_delta = rate_limit_ * dt;

    cur_yaw_ = slew(cur_yaw_, target_yaw_, max_delta);
    cur_pitch_ = slew(cur_pitch_, target_pitch_, max_delta);

    std_msgs::msg::Float64 m;
    m.data = cur_yaw_;
    pub_yaw_->publish(m);
    m.data = cur_pitch_;
    pub_pitch_->publish(m);
  }

  double rate_limit_ = 1.5;
  double publish_rate_ = 50.0;
  double target_yaw_ = 0.0;
  double target_pitch_ = 0.0;
  double cur_yaw_ = 0.0;
  double cur_pitch_ = 0.0;
  int64_t last_tick_ns_ = 0;
  bool has_last_tick_ = false;

  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr pub_yaw_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr pub_pitch_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr sub_yaw_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr sub_pitch_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<GimbalCmdNode>());
  rclcpp::shutdown();
  return 0;
}
