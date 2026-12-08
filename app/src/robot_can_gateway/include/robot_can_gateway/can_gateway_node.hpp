#pragma once

#include <atomic>
#include <cstdint>
#include <string>
#include <thread>

#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <diagnostic_msgs/msg/diagnostic_status.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/magnetic_field.hpp>
#include <std_msgs/msg/bool.hpp>

#include "robot_can_gateway/can_interface.hpp"
#include "robot_can_gateway/kinematics.hpp"
#include "robot_can_gateway/ring_buffer.hpp"

namespace robot_can_gateway
{

class CanGatewayNode : public rclcpp::Node
{
public:
	explicit CanGatewayNode(const std::string &can_iface = "can0");
	~CanGatewayNode() override;

	void start();
	bool had_fatal_error() const { return fatal_error_.load(std::memory_order_acquire); }

private:
	void can_read_loop();
	void process_telemetry();
	void publish_odom_raw(const nav_msgs::msg::Odometry &msg);
	void publish_imu(const sensor_msgs::msg::Imu &msg);
	void cmd_vel_callback(const geometry_msgs::msg::Twist::SharedPtr msg);
	void estop_callback(const std_msgs::msg::Bool::SharedPtr msg);
	void can_tx_timer_callback();
	bool write_frame(const struct can_frame &frame, const char *description);
	void publish_diagnostics();

	CanInterface can_iface_;
	CanRingBuffer ringbuf_;
	rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_raw_pub_;
	rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
	rclcpp::Publisher<sensor_msgs::msg::MagneticField>::SharedPtr mag_pub_;
	rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diag_pub_;
	rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
	rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr estop_sub_;
	rclcpp::TimerBase::SharedPtr process_timer_;
	rclcpp::TimerBase::SharedPtr can_tx_timer_;
	rclcpp::TimerBase::SharedPtr stats_timer_;

	std::atomic<double> cached_vx_{0.0};
	std::atomic<double> cached_wz_{0.0};
	std::atomic<int64_t> last_cmd_vel_ns_{0};  // steady clock
	std::atomic<bool> emergency_requested_{true};
	std::atomic<bool> emergency_latched_{true};  // fail closed until explicitly released after fresh MCU status
	std::atomic<bool> estop_release_pending_{false};
	std::atomic<int64_t> estop_release_sent_ns_{0};
	std::atomic<bool> mcu_status_seen_{false};
	std::atomic<uint8_t> mcu_status_flags_{0};
	std::atomic<uint8_t> mcu_fault_code_{0};
	std::atomic<int64_t> last_mcu_status_ns_{0};  // steady clock
	int64_t last_diagnostics_ns_{0};  // executor thread only
	uint64_t prev_invalid_frames_{0};
	uint64_t prev_tx_failures_{0};
	uint64_t prev_read_errors_{0};

	OdometryPose odom_pose_{0.0, 0.0, 0.0};
	double cached_accel_x_{0.0};
	double cached_accel_y_{0.0};
	double cached_accel_z_{0.0};
	int64_t last_odom_rx_ns_{0};  // executor thread only
	uint64_t observed_drop_count_{0};
	bool odom_dt_warning_pending_{false};

	double max_linear_speed_{MAX_LINEAR_SPEED};
	double max_angular_speed_{MAX_ANGULAR_SPEED};
	double imu_accel_variance_{0.04};
	double imu_gyro_variance_{0.0025};
	double odom_linear_variance_{0.04};
	double odom_angular_variance_{0.25};  // larger because no steering feedback

	std::atomic<uint64_t> frame_counts_[8];
	uint64_t prev_counts_[8]{};
	std::atomic<uint64_t> invalid_frames_{0};
	std::atomic<uint64_t> tx_failures_{0};
	std::atomic<uint64_t> read_errors_{0};
	std::atomic<uint64_t> odom_gap_count_{0};
	std::atomic<int64_t> last_heartbeat_ns_{0};  // steady clock
	std::atomic<int64_t> last_can_rx_ns_{0};     // steady clock
	std::atomic<bool> running_{false};
	std::atomic<bool> fatal_error_{false};
	std::thread can_thread_;
};

} // namespace robot_can_gateway
