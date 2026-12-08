#include "robot_can_gateway/can_gateway_node.hpp"
#include "robot_can_gateway/can_protocol.hpp"
#include "robot_can_gateway/realtime.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <stdexcept>

namespace robot_can_gateway
{
namespace
{

int64_t steady_now_ns()
{
	return std::chrono::duration_cast<std::chrono::nanoseconds>(
		std::chrono::steady_clock::now().time_since_epoch()).count();
}

int64_t realtime_now_ns()
{
	return std::chrono::duration_cast<std::chrono::nanoseconds>(
		std::chrono::system_clock::now().time_since_epoch()).count();
}

void set_diagonal(double *covariance, double variance)
{
	std::fill(covariance, covariance + 9, 0.0);
	covariance[0] = variance;
	covariance[4] = variance;
	covariance[8] = variance;
}

} // namespace

CanGatewayNode::CanGatewayNode(const std::string &can_iface) : Node("can_gateway")
{
	declare_parameter("can_interface", can_iface);
	declare_parameter("max_linear_speed", MAX_LINEAR_SPEED);
	declare_parameter("max_angular_speed", MAX_ANGULAR_SPEED);
	declare_parameter("imu_accel_variance", imu_accel_variance_);
	declare_parameter("imu_gyro_variance", imu_gyro_variance_);
	declare_parameter("odom_linear_variance", odom_linear_variance_);
	declare_parameter("odom_angular_variance", odom_angular_variance_);

	const std::string ifname = get_parameter("can_interface").as_string();
	max_linear_speed_ = std::clamp(get_parameter("max_linear_speed").as_double(),
		0.01, MAX_LINEAR_SPEED);
	max_angular_speed_ = std::clamp(get_parameter("max_angular_speed").as_double(),
		0.01, MAX_ANGULAR_SPEED);
	imu_accel_variance_ = std::max(1e-6, get_parameter("imu_accel_variance").as_double());
	imu_gyro_variance_ = std::max(1e-6, get_parameter("imu_gyro_variance").as_double());
	odom_linear_variance_ = std::max(1e-6, get_parameter("odom_linear_variance").as_double());
	odom_angular_variance_ = std::max(1e-6, get_parameter("odom_angular_variance").as_double());

	if (!can_iface_.open(ifname)) {
		const std::string error = "Failed to open CAN interface '" + ifname + "': " +
			can_iface_.get_last_error();
		RCLCPP_ERROR(get_logger(), "%s", error.c_str());
		throw std::runtime_error(error);
	}
	RCLCPP_INFO(get_logger(), "Opened CAN interface '%s'", ifname.c_str());
	for (auto &count : frame_counts_) count.store(0, std::memory_order_relaxed);

	odom_raw_pub_ = create_publisher<nav_msgs::msg::Odometry>("/odom_raw",
		rclcpp::QoS(1).best_effort());
	imu_pub_ = create_publisher<sensor_msgs::msg::Imu>("/imu",
		rclcpp::QoS(1).best_effort());
	mag_pub_ = create_publisher<sensor_msgs::msg::MagneticField>("/mag",
		rclcpp::QoS(1).best_effort());
	diag_pub_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
		"/diagnostics", rclcpp::QoS(1).reliable());
	cmd_vel_sub_ = create_subscription<geometry_msgs::msg::Twist>(
		"/cmd_vel", rclcpp::QoS(10).reliable(),
		std::bind(&CanGatewayNode::cmd_vel_callback, this, std::placeholders::_1));
	estop_sub_ = create_subscription<std_msgs::msg::Bool>(
		"/emergency_stop", rclcpp::QoS(1).reliable(),
		std::bind(&CanGatewayNode::estop_callback, this, std::placeholders::_1));
	process_timer_ = create_wall_timer(std::chrono::milliseconds(4),
		std::bind(&CanGatewayNode::process_telemetry, this));
	can_tx_timer_ = create_wall_timer(std::chrono::milliseconds(10),
		std::bind(&CanGatewayNode::can_tx_timer_callback, this));
	stats_timer_ = create_wall_timer(std::chrono::seconds(1),
		std::bind(&CanGatewayNode::publish_diagnostics, this));
}

CanGatewayNode::~CanGatewayNode()
{
	running_.store(false, std::memory_order_release);
	can_iface_.close();  // shutdown wakes read/poll before joining
	if (can_thread_.joinable()) can_thread_.join();
}

void CanGatewayNode::start()
{
	bool expected = false;
	if (!running_.compare_exchange_strong(expected, true)) return;
	can_thread_ = std::thread(&CanGatewayNode::can_read_loop, this);
}

void CanGatewayNode::can_read_loop()
{
	const int rt_error = set_realtime_priority(80);
	if (rt_error != 0) {
		RCLCPP_WARN(get_logger(),
			"Failed to set SCHED_FIFO 80 for CAN read thread: %s", std::strerror(rt_error));
	}

	ReceivedCanFrame received = {};
	while (running_.load(std::memory_order_acquire)) {
		const auto result = can_iface_.read(&received.frame, &received.realtime_rx_ns);
		if (result == CanInterface::ReadResult::kNoData) {
			std::this_thread::sleep_for(std::chrono::milliseconds(1));
			continue;
		}
		if (result == CanInterface::ReadResult::kError) {
			if (!running_.load(std::memory_order_acquire)) break;
			read_errors_.fetch_add(1, std::memory_order_relaxed);
			fatal_error_.store(true, std::memory_order_release);
			running_.store(false, std::memory_order_release);
			RCLCPP_FATAL(get_logger(), "Fatal CAN read error: %s",
				can_iface_.get_last_error().c_str());
			rclcpp::shutdown();
			break;
		}

		received.steady_ns = steady_now_ns();
		received.ros_ns = now().nanoseconds();
		if (!protocol::is_valid_telemetry_frame(received.frame)) {
			invalid_frames_.fetch_add(1, std::memory_order_relaxed);
			continue;
		}
		if (!ringbuf_.push(received)) {
			frame_counts_[6].fetch_add(1, std::memory_order_relaxed);
		}
	}
	RCLCPP_INFO(get_logger(), "CAN read thread exiting");
}

void CanGatewayNode::process_telemetry()
{
	ReceivedCanFrame frames[64];
	const size_t n = ringbuf_.pop_all(frames, 64);
	for (size_t i = 0; i < n; ++i) {
		const auto &received = frames[i];
		const auto &f = received.frame;
		frame_counts_[7].fetch_add(1, std::memory_order_relaxed);
		last_can_rx_ns_.store(received.steady_ns, std::memory_order_relaxed);

		switch (f.can_id & CAN_SFF_MASK) {
		case 0x201: {
			frame_counts_[0].fetch_add(1, std::memory_order_relaxed);
			const auto s = protocol::decode_motor_speeds(f);
			const WheelSpeeds ws = {s.m1, s.m2, s.m3, s.m4};
			const VehicleTwist vt = forward_kinematics(ws);  // no steering feedback exists

			bool integrate = true;
			const uint64_t current_drops = frame_counts_[6].load(std::memory_order_relaxed);
			if (current_drops != observed_drop_count_) {
				integrate = false;
				++odom_gap_count_;
				odom_dt_warning_pending_ = true;
				observed_drop_count_ = current_drops;
			}
			if (last_odom_rx_ns_ == 0) {
				integrate = false;  // no previous sample => no measurable interval
			} else if (received.steady_ns <= last_odom_rx_ns_) {
				integrate = false;
				odom_dt_warning_pending_ = true;
			}
			const double dt = (last_odom_rx_ns_ == 0) ? 0.0 :
				(received.steady_ns - last_odom_rx_ns_) * 1e-9;
			last_odom_rx_ns_ = received.steady_ns;

			if (dt > MAX_ODOMETRY_DT) {
				integrate = false;
				++odom_gap_count_;
				odom_dt_warning_pending_ = true;
			}
			if (integrate) {
				odometry_integrate(odom_pose_, vt, dt);
			}
			if (odom_dt_warning_pending_) {
				RCLCPP_WARN(get_logger(),
					"Odometry time discontinuity: long/non-positive interval was not "
					"silently integrated as a nominal 8 ms sample");
				odom_dt_warning_pending_ = false;
			}

			auto msg = nav_msgs::msg::Odometry();
			msg.header.stamp = rclcpp::Time(received.ros_ns, get_clock()->get_clock_type());
			msg.header.frame_id = "odom";
			msg.child_frame_id = "base_footprint";
			msg.pose.pose.position.x = odom_pose_.x;
			msg.pose.pose.position.y = odom_pose_.y;
			const double half_theta = odom_pose_.θ * 0.5;
			msg.pose.pose.orientation.z = std::sin(half_theta);
			msg.pose.pose.orientation.w = std::cos(half_theta);
			msg.twist.twist.linear.x = vt.v_x;
			msg.twist.twist.angular.z = vt.w_z;
			std::fill(msg.pose.covariance.begin(), msg.pose.covariance.end(), 0.0);
			msg.pose.covariance[0] = odom_linear_variance_;
			msg.pose.covariance[7] = odom_linear_variance_;
			msg.pose.covariance[35] = odom_angular_variance_;
			std::fill(msg.twist.covariance.begin(), msg.twist.covariance.end(), 0.0);
			msg.twist.covariance[0] = odom_linear_variance_;
			msg.twist.covariance[35] = odom_angular_variance_;
			publish_odom_raw(msg);
			break;
		}
		case 0x202:
			frame_counts_[1].fetch_add(1, std::memory_order_relaxed);
			break;
		case 0x203: {
			frame_counts_[2].fetch_add(1, std::memory_order_relaxed);
			const auto si = protocol::raw_to_si(protocol::decode_imu_accel(f));
			cached_accel_x_ = si.ax;
			cached_accel_y_ = si.ay;
			cached_accel_z_ = si.az;
			break;
		}
		case 0x204: {
			frame_counts_[3].fetch_add(1, std::memory_order_relaxed);
			const auto si = protocol::raw_to_si(protocol::decode_imu_gyro(f));
			auto msg = sensor_msgs::msg::Imu();
			msg.header.stamp = rclcpp::Time(received.ros_ns, get_clock()->get_clock_type());
			msg.header.frame_id = "imu_link";
			msg.linear_acceleration.x = cached_accel_x_;
			msg.linear_acceleration.y = cached_accel_y_;
			msg.linear_acceleration.z = cached_accel_z_;
			msg.angular_velocity.x = si.gx * M_PI / 180.0;
			msg.angular_velocity.y = si.gy * M_PI / 180.0;
			msg.angular_velocity.z = si.gz * M_PI / 180.0;
			set_diagonal(msg.linear_acceleration_covariance.data(), imu_accel_variance_);
			set_diagonal(msg.angular_velocity_covariance.data(), imu_gyro_variance_);
			msg.orientation_covariance[0] = -1.0;  // orientation is not published/used
			publish_imu(msg);
			break;
		}
		case 0x205: {
			frame_counts_[4].fetch_add(1, std::memory_order_relaxed);
			const auto si = protocol::raw_to_si(protocol::decode_imu_mag_temp(f));
			auto msg = sensor_msgs::msg::MagneticField();
			msg.header.stamp = rclcpp::Time(received.ros_ns, get_clock()->get_clock_type());
			msg.header.frame_id = "imu_link";
			msg.magnetic_field.x = si.mx * 1e-6;
			msg.magnetic_field.y = si.my * 1e-6;
			msg.magnetic_field.z = si.mz * 1e-6;
			msg.magnetic_field_covariance[0] = -1.0;
			mag_pub_->publish(msg);
			break;
		}
		case 0x206: {
			frame_counts_[5].fetch_add(1, std::memory_order_relaxed);
			last_heartbeat_ns_.store(received.steady_ns, std::memory_order_relaxed);
			const auto st = protocol::decode_sys_status(f);
			mcu_status_flags_.store(st.flags, std::memory_order_release);
			mcu_fault_code_.store(st.fault_code, std::memory_order_release);
			// Missing kernel receive timestamps must fail closed, not make an old queued
			// status look fresh merely because the reader consumed it now.
			last_mcu_status_ns_.store(received.realtime_rx_ns, std::memory_order_release);

			const bool estop_active = (st.flags & protocol::SYS_FLAG_ESTOP) != 0;
			const bool fault_active =
				(st.flags & protocol::SYS_FLAG_FAULT) != 0 || st.fault_code != 0;
			if (estop_active || fault_active) {
				emergency_latched_.store(true, std::memory_order_release);
				cached_vx_.store(0.0, std::memory_order_relaxed);
				cached_wz_.store(0.0, std::memory_order_relaxed);
				last_cmd_vel_ns_.store(0, std::memory_order_relaxed);
				if (fault_active || !estop_release_pending_.load(std::memory_order_acquire)) {
					emergency_requested_.store(true, std::memory_order_release);
					estop_release_pending_.store(false, std::memory_order_release);
				}
			} else if (estop_release_pending_.load(std::memory_order_acquire)) {
				const int64_t release_sent_ns =
					estop_release_sent_ns_.load(std::memory_order_acquire);
				if (release_sent_ns > 0 && received.realtime_rx_ns > release_sent_ns) {
					// Best available state confirmation: the current protocol has no
					// command sequence/ACK, so this cannot prove a transaction-level ACK.
					estop_release_pending_.store(false, std::memory_order_release);
					emergency_requested_.store(false, std::memory_order_release);
					emergency_latched_.store(false, std::memory_order_release);
					estop_release_sent_ns_.store(0, std::memory_order_release);
					cached_vx_.store(0.0, std::memory_order_relaxed);
					cached_wz_.store(0.0, std::memory_order_relaxed);
					last_cmd_vel_ns_.store(0, std::memory_order_relaxed);
				}
			}
			RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 5000,
				"System status: flags=0x%02X fault=0x%02X", st.flags, st.fault_code);
			break;
		}
		default:
			break;
		}
	}
}

bool CanGatewayNode::write_frame(const struct can_frame &frame, const char *description)
{
	if (can_iface_.write(&frame)) return true;
	tx_failures_.fetch_add(1, std::memory_order_relaxed);
	RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
		"CAN write error (%s): %s", description, can_iface_.get_last_error().c_str());
	return false;
}

void CanGatewayNode::can_tx_timer_callback()
{
	const int64_t now_ns = steady_now_ns();
	const int64_t status_realtime_ns = last_mcu_status_ns_.load(std::memory_order_acquire);
	const bool status_fresh = status_realtime_ns > 0 &&
		realtime_now_ns() - status_realtime_ns <= 2'500'000'000LL;
	const uint8_t status_flags = mcu_status_flags_.load(std::memory_order_acquire);
	const uint8_t fault_code = mcu_fault_code_.load(std::memory_order_acquire);
	const bool mcu_estop = (status_flags & protocol::SYS_FLAG_ESTOP) != 0;
	const bool mcu_fault = (status_flags & protocol::SYS_FLAG_FAULT) != 0 || fault_code != 0;

	const bool release_pending_before_tx =
		estop_release_pending_.load(std::memory_order_acquire);
	if (!status_fresh || mcu_estop || mcu_fault) {
		emergency_latched_.store(true, std::memory_order_release);
		cached_vx_.store(0.0, std::memory_order_relaxed);
		cached_wz_.store(0.0, std::memory_order_relaxed);
		last_cmd_vel_ns_.store(0, std::memory_order_relaxed);
		if (mcu_fault) {
			emergency_requested_.store(true, std::memory_order_release);
			estop_release_pending_.store(false, std::memory_order_release);
		} else if (!release_pending_before_tx && !mcu_estop) {
			emergency_requested_.store(true, std::memory_order_release);
		}
	}

	const bool release_pending = estop_release_pending_.load(std::memory_order_acquire);
	const bool emergency_requested = emergency_requested_.load(std::memory_order_acquire);
	const int64_t last_ns = last_cmd_vel_ns_.load(std::memory_order_relaxed);
	const bool command_fresh = last_ns > 0 && now_ns - last_ns <= 200'000'000LL;
	const bool latched = emergency_latched_.load(std::memory_order_acquire) ||
		!status_fresh || mcu_estop || mcu_fault || release_pending;
	const double v = (latched || !command_fresh) ? 0.0 : std::clamp(
		cached_vx_.load(std::memory_order_relaxed), -max_linear_speed_, max_linear_speed_);
	const double w = (latched || !command_fresh) ? 0.0 : std::clamp(
		cached_wz_.load(std::memory_order_relaxed), -max_angular_speed_, max_angular_speed_);

	const AckermannCommand ack = inverse_kinematics_ackermann(v, w);
	if (!ack.valid) {
		RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
			"Rejected non-finite command or in-place rotation unsupported by Ackermann chassis");
	}
	const protocol::MotorCommand cmd = {
		(latched || !command_fresh || !ack.valid) ? static_cast<int16_t>(0) : ack.left_speed,
		0, 0,
		(latched || !command_fresh || !ack.valid) ? static_cast<int16_t>(0) : ack.right_speed};
	struct can_frame frame = {};
	frame.can_id = 0x101;
	frame.len = protocol::encode_motor_command(frame.data, cmd);
	write_frame(frame, "0x101");

	// STM32 firmware in this repository has no 0x104 receive handler; do not
	// imply that steering is being applied until the firmware protocol is implemented.

	if (emergency_requested || release_pending || !status_fresh) {
		frame = {};
		frame.can_id = 0x102;
		frame.len = 1;
		frame.data[0] = emergency_requested ? 0x01 : 0x00;
		if (write_frame(frame, "0x102") && frame.data[0] == 0x00 && release_pending) {
			// SO_TIMESTAMPNS uses CLOCK_REALTIME; compare in the same clock domain.
			estop_release_sent_ns_.store(realtime_now_ns(), std::memory_order_release);
		}
	}
}

void CanGatewayNode::cmd_vel_callback(const geometry_msgs::msg::Twist::SharedPtr msg)
{
	if (!std::isfinite(msg->linear.x) || !std::isfinite(msg->angular.z)) {
		cached_vx_.store(0.0, std::memory_order_relaxed);
		cached_wz_.store(0.0, std::memory_order_relaxed);
		last_cmd_vel_ns_.store(steady_now_ns(), std::memory_order_relaxed);
		RCLCPP_WARN(get_logger(), "Rejected NaN/Inf cmd_vel; commanding zero motion");
		return;
	}
	const double v = std::clamp(msg->linear.x, -max_linear_speed_, max_linear_speed_);
	const double w = std::clamp(msg->angular.z, -max_angular_speed_, max_angular_speed_);
	if (std::fabs(v) < 1e-6 && std::fabs(w) > 1e-6) {
		cached_vx_.store(0.0, std::memory_order_relaxed);
		cached_wz_.store(0.0, std::memory_order_relaxed);
		RCLCPP_WARN(get_logger(), "Rejected in-place rotation: Ackermann chassis cannot do it");
	} else {
		cached_vx_.store(v, std::memory_order_relaxed);
		cached_wz_.store(w, std::memory_order_relaxed);
		if (v != msg->linear.x || w != msg->angular.z) {
			RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
				"cmd_vel limited to %.2f m/s and %.2f rad/s", v, w);
		}
	}
	last_cmd_vel_ns_.store(steady_now_ns(), std::memory_order_relaxed);
}

void CanGatewayNode::estop_callback(const std_msgs::msg::Bool::SharedPtr msg)
{
	cached_vx_.store(0.0, std::memory_order_relaxed);
	cached_wz_.store(0.0, std::memory_order_relaxed);
	last_cmd_vel_ns_.store(0, std::memory_order_relaxed);
	if (msg->data) {
		emergency_requested_.store(true, std::memory_order_release);
		emergency_latched_.store(true, std::memory_order_release);
		estop_release_pending_.store(false, std::memory_order_release);
		estop_release_sent_ns_.store(0, std::memory_order_release);
	} else {
		const int64_t now_ns = steady_now_ns();
		const int64_t status_ns = last_mcu_status_ns_.load(std::memory_order_acquire);
		const bool status_fresh = status_ns > 0 && now_ns - status_ns <= 2'500'000'000LL;
		const uint8_t status_flags = mcu_status_flags_.load(std::memory_order_acquire);
		const bool fault_active = (status_flags & protocol::SYS_FLAG_FAULT) != 0 ||
			mcu_fault_code_.load(std::memory_order_acquire) != 0;
		if (!status_fresh || fault_active) {
			emergency_requested_.store(true, std::memory_order_release);
			emergency_latched_.store(true, std::memory_order_release);
			estop_release_pending_.store(false, std::memory_order_release);
			estop_release_sent_ns_.store(0, std::memory_order_release);
			RCLCPP_ERROR(get_logger(),
				"Refusing E-stop release: MCU status is stale or reports a fault");
			return;
		}
		// Require a fresh healthy MCU status after a successful release write.
		emergency_latched_.store(true, std::memory_order_release);
		estop_release_sent_ns_.store(0, std::memory_order_release);
		estop_release_pending_.store(true, std::memory_order_release);
		emergency_requested_.store(false, std::memory_order_release);
	}

	struct can_frame frame = {};
	frame.can_id = 0x102;
	frame.len = 1;
	frame.data[0] = msg->data ? 0x01 : 0x00;
	if (!write_frame(frame, "0x102")) {
		RCLCPP_ERROR(get_logger(), "Emergency-stop frame will be retried by the CAN TX loop");
	}
	RCLCPP_WARN(get_logger(), "Emergency stop %s; motion stays inhibited until MCU status confirms it",
		msg->data ? "requested" : "release requested");
}

void CanGatewayNode::publish_odom_raw(const nav_msgs::msg::Odometry &msg)
{
	auto loaned = odom_raw_pub_->borrow_loaned_message();
	if (loaned.is_valid()) {
		loaned.get() = msg;
		odom_raw_pub_->publish(std::move(loaned));
	} else {
		odom_raw_pub_->publish(msg);
	}
}

void CanGatewayNode::publish_imu(const sensor_msgs::msg::Imu &msg)
{
	auto loaned = imu_pub_->borrow_loaned_message();
	if (loaned.is_valid()) {
		loaned.get() = msg;
		imu_pub_->publish(std::move(loaned));
	} else {
		imu_pub_->publish(msg);
	}
}

void CanGatewayNode::publish_diagnostics()
{
	uint64_t counts[8];
	uint64_t deltas[8];
	for (int i = 0; i < 8; ++i) {
		counts[i] = frame_counts_[i].load(std::memory_order_relaxed);
		deltas[i] = counts[i] - prev_counts_[i];
		prev_counts_[i] = counts[i];
	}
	const int64_t now_ns = steady_now_ns();
	const double elapsed_s = last_diagnostics_ns_ > 0 ?
		std::max(1e-3, (now_ns - last_diagnostics_ns_) / 1e9) : 1.0;
	last_diagnostics_ns_ = now_ns;
	const int64_t hb_ns = last_heartbeat_ns_.load(std::memory_order_relaxed);
	const int64_t rx_ns = last_can_rx_ns_.load(std::memory_order_relaxed);
	const double hb_age = hb_ns > 0 ? (now_ns - hb_ns) / 1e9 : -1.0;
	const double rx_age = rx_ns > 0 ? (now_ns - rx_ns) / 1e9 : -1.0;

	diagnostic_msgs::msg::DiagnosticArray diag;
	diag.header.stamp = now();
	auto make_status = [&](const char *name, int index, int expected_hz) {
		const double rate_hz = static_cast<double>(deltas[index]) / elapsed_s;
		const double minimum_hz = static_cast<double>(expected_hz) * 0.5;
		diagnostic_msgs::msg::DiagnosticStatus status;
		status.name = name;
		status.level = rate_hz >= minimum_hz ? diagnostic_msgs::msg::DiagnosticStatus::OK :
			diagnostic_msgs::msg::DiagnosticStatus::WARN;
		status.message = std::to_string(rate_hz) + " Hz (expected ~" +
			std::to_string(expected_hz) + " Hz; minimum " + std::to_string(minimum_hz) + " Hz)";
		return status;
	};
	diag.status.push_back(make_status("CAN 0x201 Speeds", 0, 125));
	diag.status.push_back(make_status("CAN 0x202 PWM", 1, 10));
	diag.status.push_back(make_status("CAN 0x203 Accel", 2, 250));
	diag.status.push_back(make_status("CAN 0x204 Gyro", 3, 250));
	diag.status.push_back(make_status("CAN 0x205 Mag", 4, 20));

	diagnostic_msgs::msg::DiagnosticStatus heartbeat;
	heartbeat.name = "STM32 Heartbeat";
	heartbeat.level = hb_age < 0 ? diagnostic_msgs::msg::DiagnosticStatus::STALE :
		(hb_age > 2.0 ? diagnostic_msgs::msg::DiagnosticStatus::ERROR :
		diagnostic_msgs::msg::DiagnosticStatus::OK);
	heartbeat.message = hb_age < 0 ? "No heartbeat received" :
		"Last heartbeat " + std::to_string(hb_age) + " s ago";
	diag.status.push_back(heartbeat);

	const uint64_t invalid_total = invalid_frames_.load();
	const uint64_t tx_failure_total = tx_failures_.load();
	const uint64_t read_error_total = read_errors_.load();
	const uint64_t invalid_delta = invalid_total - prev_invalid_frames_;
	const uint64_t tx_failure_delta = tx_failure_total - prev_tx_failures_;
	const uint64_t read_error_delta = read_error_total - prev_read_errors_;
	prev_invalid_frames_ = invalid_total;
	prev_tx_failures_ = tx_failure_total;
	prev_read_errors_ = read_error_total;
	const bool status_seen = mcu_status_seen_.load(std::memory_order_acquire);
	const uint8_t status_flags = mcu_status_flags_.load(std::memory_order_acquire);
	const uint8_t fault_code = mcu_fault_code_.load(std::memory_order_acquire);
	const int64_t status_realtime_ns = last_mcu_status_ns_.load(std::memory_order_acquire);
	const double status_age_s = status_realtime_ns > 0 ?
		(realtime_now_ns() - status_realtime_ns) / 1e9 : -1.0;
	const bool mcu_fault = (status_flags & protocol::SYS_FLAG_FAULT) != 0 || fault_code != 0;

	diagnostic_msgs::msg::DiagnosticStatus safety;
	safety.name = "CAN Safety and Odometry";
	safety.level = emergency_latched_.load() || mcu_fault || invalid_delta > 0 ||
		tx_failure_delta > 0 || read_error_delta > 0 || deltas[6] > 0 ?
		diagnostic_msgs::msg::DiagnosticStatus::WARN : diagnostic_msgs::msg::DiagnosticStatus::OK;
	safety.message = mcu_fault ? "MCU reports a fault; motion is inhibited" :
		(emergency_latched_.load() ?
		"E-stop latched locally; motor frames forced to zero (MCU ACK is best-effort)" :
		"No steering feedback: odom uses rear-wheel differential estimate with high covariance");
	auto add_value = [&](const char *key, uint64_t value) {
		safety.values.push_back(diagnostic_msgs::msg::KeyValue()
			.set__key(key).set__value(std::to_string(value)));
	};
	add_value("invalid_frames", invalid_total);
	add_value("invalid_frames_since_last_diagnostic", invalid_delta);
	add_value("tx_failures", tx_failure_total);
	add_value("tx_failures_since_last_diagnostic", tx_failure_delta);
	add_value("read_errors", read_error_total);
	add_value("read_errors_since_last_diagnostic", read_error_delta);
	add_value("ring_overflow_frames", frame_counts_[6].load());
	add_value("odometry_gap_count", odom_gap_count_.load());
	add_value("estop_latched", emergency_latched_.load() ? 1 : 0);
	add_value("mcu_status_seen", status_seen ? 1 : 0);
	add_value("mcu_status_flags", status_flags);
	add_value("mcu_fault_code", fault_code);
	safety.values.push_back(diagnostic_msgs::msg::KeyValue()
		.set__key("mcu_status_age_s").set__value(std::to_string(status_age_s)));
	diag.status.push_back(safety);

	diagnostic_msgs::msg::DiagnosticStatus bus;
	bus.name = "CAN Bus";
	bus.level = rx_age < 0 ? diagnostic_msgs::msg::DiagnosticStatus::STALE :
		(rx_age > 1.0 ? diagnostic_msgs::msg::DiagnosticStatus::ERROR :
		diagnostic_msgs::msg::DiagnosticStatus::OK);
	bus.message = rx_age < 0 ? "No valid CAN telemetry received" :
		"Last valid frame " + std::to_string(rx_age) + " s ago";
	diag.status.push_back(bus);
	diag_pub_->publish(diag);
}

} // namespace robot_can_gateway

int main(int argc, char **argv)
{
	rclcpp::init(argc, argv);
	int exit_code = 0;
	try {
		auto node = std::make_shared<robot_can_gateway::CanGatewayNode>();
		node->start();
		const int rt_error = robot_can_gateway::set_realtime_priority(75);
		if (rt_error != 0) {
			RCLCPP_WARN(rclcpp::get_logger("can_gateway"),
				"Failed to set SCHED_FIFO 75 for executor thread: %s", std::strerror(rt_error));
		}
		rclcpp::spin(node);
		if (node->had_fatal_error()) exit_code = 2;
	} catch (const std::exception &error) {
		RCLCPP_FATAL(rclcpp::get_logger("can_gateway"), "Startup failure: %s", error.what());
		exit_code = 1;
	}
	rclcpp::shutdown();
	return exit_code;
}
