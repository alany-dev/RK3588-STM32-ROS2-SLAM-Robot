// odom_tf_node.cpp — 把 Gazebo 的里程计整理成 ROS2 规范形式
//
// 为什么需要它：
//   1) gz-sim 的 AckermannSteering 系统只发 nav_msgs/Odometry 消息，不发 TF，
//      所以 /tf 里没有 odom -> base_footprint，SLAM/Nav2 拿不到位姿。
//   2) 它发出的 header.frame_id 会带模型名前缀（例如 tars_robot/odom），
//      与 SLAM 配置里的 odom_frame: odom 对不上，tf 树直接断掉。
//
// 本节点把两者都修正掉：订阅桥接过来的原始里程计，重新发布成 frame_id 规范的
// /odom，并广播 odom -> base_footprint 的 TF。
//
// 订阅:
//   /odom_gz    nav_msgs/Odometry   (gz 原始输出，frame_id 不可信)
// 发布:
//   /odom       nav_msgs/Odometry   (frame_id: odom, child: base_footprint)
//   /tf         tf2 odom -> base_footprint
//
// 实机上这段等价于 robot_localization 的 ekf_node（/odom + /imu 融合后发 TF），
// 所以放在 robot_sim 包里，只在仿真时启用。
#include <memory>
#include <string>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/transform_broadcaster.h>

class OdomTfNode : public rclcpp::Node
{
public:
  explicit OdomTfNode(const rclcpp::NodeOptions & opts = rclcpp::NodeOptions())
  : rclcpp::Node("odom_tf", opts)
  {
    odom_frame_ = declare_parameter<std::string>("odom_frame", "odom");
    base_frame_ = declare_parameter<std::string>("base_frame", "base_footprint");
    publish_tf_ = declare_parameter<bool>("publish_tf", true);
    input_topic_ = declare_parameter<std::string>("input_topic", "/odom_gz");
    output_topic_ = declare_parameter<std::string>("output_topic", "/odom");

    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

    // 里程计是高频状态量，用 SensorDataQoS 避免积压旧帧。
    pub_ = create_publisher<nav_msgs::msg::Odometry>(output_topic_, rclcpp::SensorDataQoS());
    sub_ = create_subscription<nav_msgs::msg::Odometry>(
      input_topic_, rclcpp::SensorDataQoS(),
      [this](const nav_msgs::msg::Odometry::SharedPtr msg) { on_odom(*msg); });

    RCLCPP_INFO(
      get_logger(), "里程计整理节点就绪: %s -> %s, TF %s -> %s (publish_tf=%d)",
      input_topic_.c_str(), output_topic_.c_str(),
      odom_frame_.c_str(), base_frame_.c_str(), static_cast<int>(publish_tf_));
  }

private:
  void on_odom(const nav_msgs::msg::Odometry & in)
  {
    nav_msgs::msg::Odometry out = in;
    out.header.frame_id = odom_frame_;
    out.child_frame_id = base_frame_;
    if (out.header.stamp.sec == 0 && out.header.stamp.nanosec == 0) {
      out.header.stamp = now();
    }
    pub_->publish(out);

    if (!publish_tf_) {
      return;
    }

    geometry_msgs::msg::TransformStamped tf;
    tf.header = out.header;
    tf.child_frame_id = base_frame_;
    tf.transform.translation.x = in.pose.pose.position.x;
    tf.transform.translation.y = in.pose.pose.position.y;
    tf.transform.translation.z = in.pose.pose.position.z;
    tf.transform.rotation = in.pose.pose.orientation;
    tf_broadcaster_->sendTransform(tf);
  }

  std::string odom_frame_ = "odom";
  std::string base_frame_ = "base_footprint";
  std::string input_topic_ = "/odom_gz";
  std::string output_topic_ = "/odom";
  bool publish_tf_ = true;

  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<OdomTfNode>());
  rclcpp::shutdown();
  return 0;
}
