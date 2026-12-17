#include "robot_can_gateway/can_gateway_node.hpp"
#include "robot_can_gateway/can_protocol.hpp"
#include "robot_can_gateway/realtime.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cerrno>
#include <cmath>
#include <cstring>
#include <exception>
#include <functional>
#include <limits>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <type_traits>
#include <utility>

#include <rclcpp/executors/multi_threaded_executor.hpp>
#include <rmw/qos_profiles.h>

namespace robot_can_gateway
{
namespace
{
const std::array<CalibParamDef, 23> &calib_param_defs()
{
	static const std::array<CalibParamDef, 23> defs{{
		{"tilt.center_us", 1, false}, {"tilt.min_us", 2, false},
		{"tilt.max_us", 3, false}, {"tilt.us_per_deg", 4, true},
		{"tilt.min_deg", 5, true}, {"tilt.max_deg", 6, true},
		{"pan.center_us", 7, false}, {"pan.min_us", 8, false},
		{"pan.max_us", 9, false}, {"pan.us_per_deg", 10, true},
		{"pan.min_deg", 11, true}, {"pan.max_deg", 12, true},
		{"steer.center_us", 13, false}, {"steer.min_us", 14, false},
		{"steer.max_us", 15, false}, {"steer.us_per_deg", 16, true},
		{"steer.min_deg", 17, true}, {"steer.max_deg", 18, true},
		{"chassis.wheel_diameter_mm", 19, true},
		{"chassis.gear_ratio", 20, true},
		{"chassis.encoder_lines", 21, false},
		{"chassis.wheelbase_mm", 22, true},
		{"chassis.track_width_mm", 23, true},
	}};
	return defs;
}

bool is_integer_like(double v)
{
	return std::isfinite(v) && std::fabs(v - std::round(v)) < 1e-6;
}

constexpr int64_t CMD_TIMEOUT_NS = 200'000'000LL;
constexpr uint64_t FRAME_FRESHNESS_NS = 100'000'000ULL;
constexpr int16_t MAX_WHEEL_SPEED_MM_S = 2000;
constexpr double MIN_ACKERMANN_SPEED_M_S = 0.02;
constexpr double DEG_TO_RAD = 0.01745329251994329577;
constexpr uint16_t MAX_BATTERY_MV = 60000;
constexpr uint64_t ESTOP_RELEASE_RETRY_NS = 100'000'000ULL;
// Fallback for RMW builds without a receive stamp: messages delivered inside
// this window after a stop/fault epoch are treated as possibly queued before
// it and rejected. Long enough to cover a queued Delivered message, short
// enough that an operator's deliberate release still works immediatelyish.
constexpr uint64_t COMMAND_SETTLE_NS = 300'000'000ULL;
constexpr uint8_t GIMBAL_VALID = protocol::CMD_FLAG_VALID;

uint64_t monotonic_now_ns()
{
	return static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(
		std::chrono::steady_clock::now().time_since_epoch()).count());
}

void set_pose_covariance(nav_msgs::msg::Odometry &msg)
{
	// Uncalibrated provisional variances; replace after stationary/drive testing.
	msg.pose.covariance[0] = 0.25;
	msg.pose.covariance[7] = 0.25;
	msg.pose.covariance[35] = 0.10;
	msg.pose.covariance[14] = 1e6;
	msg.pose.covariance[21] = 1e6;
	msg.pose.covariance[28] = 1e6;
}

// The RMW receive timestamp used by rclcpp::MessageInfo is a system-clock
// instant, not the steady clock the rest of this node measures durations on.
int64_t system_now_ns()
{
	return std::chrono::duration_cast<std::chrono::nanoseconds>(
		std::chrono::system_clock::now().time_since_epoch()).count();
}

// rmw_message_info_t only carries `received_timestamp` on newer RMW releases;
// the Humble-era structure has no such member, so referencing it directly would
// fail to compile on the target platform. Probing the type the RMW actually
// returns keeps this node buildable everywhere: on Humble the probe is false and
// the callbacks use their stamp-free settle window instead of pretending to
// order messages they cannot order.
template <typename T, typename = void>
struct has_received_timestamp : std::false_type {};

template <typename T>
struct has_received_timestamp<T,
	std::void_t<decltype(std::declval<T>().received_timestamp)>> : std::true_type {};

using rmw_info_type = std::decay_t<decltype(
	std::declval<const rclcpp::MessageInfo &>().get_rmw_message_info())>;

int64_t rmw_receive_stamp(const rclcpp::MessageInfo & info)
{
	if constexpr (has_received_timestamp<rmw_info_type>::value) {
		return static_cast<int64_t>(info.get_rmw_message_info().received_timestamp);
	} else {
		(void)info;
		return 0;
	}
}

} // namespace

CanGatewayNode::CanGatewayNode(const std::string &can_iface)
	: Node("can_gateway"),
	  cached_vx_(0.0), cached_wz_(0.0), last_cmd_vel_ns_(0),
	  estop_active_(true), estop_release_authorized_(false),
	  mcu_estop_active_(true), estop_release_pending_(false),
	  last_estop_release_attempt_ns_(0), last_estop_release_sent_monotonic_ns_(0),
	  estop_release_failures_(0),
	  motor_sequence_(0), estop_sequence_(0),
	  estop_stop_epoch_system_ns_(0), estop_stop_epoch_monotonic_ns_(0),
	  rx_timestamp_supported_(false),
	  gimbal_pan_deg_x100_(0), gimbal_tilt_deg_x100_(0), gimbal_enabled_(false),
	  gimbal_sequence_(0), tx_tick_(0),
	  steer_deg_x100_(0), steer_sequence_(0), steer_cmd_seen_(false),
	  odom_pose_{0.0, 0.0, 0.0},
	  have_accel_(false), last_accel_received_monotonic_ns_(0),
	  previous_speed_monotonic_ns_(0), cached_accel_x_(0.0), cached_accel_y_(0.0),
	  cached_accel_z_(0.0), cached_imu_temperature_c_(25.0),
	  sequence_seen_{false, false, false, false}, last_status_ns_(0),
	  last_can_rx_ns_(0), last_status_flags_(0), last_fault_code_(0),
	  last_battery_mv_(0), last_battery_valid_(false), last_gimbal_enabled_(false),
	  running_(false)
{
	{
		std::lock_guard<std::mutex> lock(motion_mutex_);
		motion_test_lease_.seed_tokens(monotonic_now_ns());
	}
	this->declare_parameter("can_interface", can_iface);
	declare_calibration_parameters();
	const std::string ifname = this->get_parameter("can_interface").as_string();
	if (!can_iface_.open(ifname)) {
		RCLCPP_FATAL(get_logger(), "Failed to open CAN interface '%s': %s",
			ifname.c_str(), can_iface_.get_last_error().c_str());
		throw std::runtime_error("CAN interface initialization failed");
	}
	RCLCPP_INFO(get_logger(), "Opened CAN interface '%s'", ifname.c_str());

	for (auto &counter : frame_counts_) counter.store(0, std::memory_order_relaxed);
	last_sequence_.fill(0);
	sequence_seen_.fill(false);
	std::memset(prev_counts_, 0, sizeof(prev_counts_));

	odom_raw_pub_ = create_publisher<nav_msgs::msg::Odometry>("/odom_raw",
		rclcpp::QoS(1).best_effort());
	imu_pub_ = create_publisher<sensor_msgs::msg::Imu>("/imu",
		rclcpp::QoS(1).best_effort());
	battery_pub_ = create_publisher<sensor_msgs::msg::BatteryState>("/battery_state",
		rclcpp::QoS(1).reliable());
	joint_state_pub_ = create_publisher<sensor_msgs::msg::JointState>("/joint_states",
		rclcpp::QoS(10).best_effort());
	diag_pub_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>("/diagnostics",
		rclcpp::QoS(1).reliable());

	cmd_vel_sub_ = create_subscription<geometry_msgs::msg::Twist>("/cmd_vel",
		rclcpp::QoS(1).reliable(),
		std::bind(&CanGatewayNode::cmd_vel_callback, this,
			std::placeholders::_1, std::placeholders::_2));
	estop_sub_ = create_subscription<std_msgs::msg::Bool>("/emergency_stop",
		rclcpp::QoS(1).reliable(),
		std::bind(&CanGatewayNode::estop_callback, this,
			std::placeholders::_1, std::placeholders::_2));
	gimbal_sub_ = create_subscription<geometry_msgs::msg::Vector3>("/gimbal_cmd",
		rclcpp::QoS(10).reliable(),
		std::bind(&CanGatewayNode::gimbal_callback, this, std::placeholders::_1));
	steer_sub_ = create_subscription<std_msgs::msg::Float32>("/steer_cmd",
		rclcpp::QoS(10).reliable(),
		std::bind(&CanGatewayNode::steer_callback, this, std::placeholders::_1));

	process_timer_ = create_wall_timer(std::chrono::milliseconds(4),
		std::bind(&CanGatewayNode::process_telemetry, this));
	can_tx_timer_ = create_wall_timer(std::chrono::milliseconds(10),
		std::bind(&CanGatewayNode::can_tx_timer_callback, this));
	joint_state_timer_ = create_wall_timer(std::chrono::milliseconds(20),
		std::bind(&CanGatewayNode::publish_joint_states, this));
	stats_timer_ = create_wall_timer(std::chrono::seconds(1),
		std::bind(&CanGatewayNode::publish_diagnostics, this));

	calib_service_group_ = create_callback_group(rclcpp::CallbackGroupType::Reentrant);
	calib_srv_ = create_service<robot_can_gateway::srv::CalibCommand>(
		"/calibration/command",
		std::bind(&CanGatewayNode::handle_calib_service, this,
			std::placeholders::_1, std::placeholders::_2),
		rmw_qos_profile_services_default, calib_service_group_);
	motion_test_lease_srv_ = create_service<robot_can_gateway::srv::MotionTestLease>(
		"/motion_test/lease",
		std::bind(&CanGatewayNode::handle_motion_test_lease, this,
			std::placeholders::_1, std::placeholders::_2),
		rmw_qos_profile_services_default, calib_service_group_);
}

CanGatewayNode::~CanGatewayNode()
{
	running_.store(false, std::memory_order_release);
	if (can_thread_.joinable()) can_thread_.join();
	can_iface_.close();
}

bool CanGatewayNode::start()
{
	if (!can_iface_.is_open() || can_thread_.joinable()) return false;
	running_.store(true, std::memory_order_release);
	can_thread_ = std::thread(&CanGatewayNode::can_read_loop, this);
	return true;
}

bool CanGatewayNode::can_ready() const
{
	return can_iface_.is_open();
}

bool CanGatewayNode::valid_command_input(double value, double limit) const
{
	return std::isfinite(value) && std::abs(value) <= limit;
}

bool CanGatewayNode::accept_sequence(std::size_t index, uint8_t sequence,
	uint64_t received_ns)
{
	if (index >= last_sequence_.size()) return false;
	constexpr uint64_t timeout_ns[] = {
		100'000'000ULL, 500'000'000ULL, 100'000'000ULL, 3'000'000'000ULL};
	if (sequence_seen_[index]) {
		if (received_ns < sequence_received_ns_[index]) return false;
		const uint8_t delta = static_cast<uint8_t>(sequence - last_sequence_[index]);
		const bool gap = received_ns - sequence_received_ns_[index] >= timeout_ns[index];
		if (delta == 0 || (!gap && delta >= 128)) return false;
		if (gap && index == 0) previous_speed_monotonic_ns_ = 0;
	}
	last_sequence_[index] = sequence;
	sequence_seen_[index] = true;
	sequence_received_ns_[index] = received_ns;
	return true;
}

void CanGatewayNode::can_read_loop()
{
	if (set_realtime_priority(80) != 0) {
		RCLCPP_WARN(get_logger(), "Failed to set SCHED_FIFO 80 for CAN read thread: %s",
			strerror(errno));
	}
	struct can_frame frame = {};
	while (running_.load(std::memory_order_acquire)) {
		if (!can_iface_.read(&frame)) {
			if (can_iface_.timed_out()) continue;
			if (!running_.load(std::memory_order_acquire)) break;
			RCLCPP_ERROR(get_logger(), "CAN read error: %s",
				can_iface_.get_last_error().c_str());
			can_rx_fault_.store(true, std::memory_order_release);
			break;
		}
		if (ringbuf_.push(frame, monotonic_now_ns(), now().nanoseconds())) continue;
		frame_counts_[6].fetch_add(1, std::memory_order_relaxed);
	}
	RCLCPP_INFO(get_logger(), "CAN read thread exiting");
}

void CanGatewayNode::process_telemetry()
{
	CanFrameSample samples[64];
	const size_t count = ringbuf_.pop_all(samples, 64);
	for (size_t i = 0; i < count; ++i) {
		const auto &frame = samples[i].frame;
		const uint32_t id = frame.can_id & CAN_SFF_MASK;
		frame_counts_[7].fetch_add(1, std::memory_order_relaxed);
		const int64_t receive_ros_ns = samples[i].received_ros_ns;
		last_can_rx_ns_.store(receive_ros_ns, std::memory_order_relaxed);

		if ((frame.can_id & (CAN_EFF_FLAG | CAN_RTR_FLAG | CAN_ERR_FLAG)) != 0 ||
			protocol::expected_dlc(id) == 0 || frame.can_dlc != protocol::expected_dlc(id)) {
			frame_counts_[5].fetch_add(1, std::memory_order_relaxed);
			continue;
		}
		if (id == protocol::CAN_ID_CALIB_REPLY) {
			/* Calibration replies are rare and may arrive after a 1-2 s flash
			 * erase; never discard them for age. */
			protocol::CalibReply reply{};
			if (protocol::decode_calib_reply(frame, reply)) handle_calib_reply(reply);
			else frame_counts_[5].fetch_add(1, std::memory_order_relaxed);
			continue;
		}
		if (monotonic_now_ns() - samples[i].received_monotonic_ns > FRAME_FRESHNESS_NS) {
			frame_counts_[5].fetch_add(1, std::memory_order_relaxed);
			continue;
		}

		switch (id) {
		case protocol::CAN_ID_MOTOR_SPEED: {
			protocol::TwoWheelSpeeds raw{};
			if (!protocol::decode_motor_speeds(frame, raw) ||
				std::abs(static_cast<int>(raw.left_mm_s)) > MAX_WHEEL_SPEED_MM_S ||
				std::abs(static_cast<int>(raw.right_mm_s)) > MAX_WHEEL_SPEED_MM_S ||
				!accept_sequence(0, raw.sequence, samples[i].received_monotonic_ns)) {
				frame_counts_[5].fetch_add(1, std::memory_order_relaxed);
				break;
			}
			frame_counts_[0].fetch_add(1, std::memory_order_relaxed);
			last_left_mm_s_.store(raw.left_mm_s, std::memory_order_relaxed);
			last_right_mm_s_.store(raw.right_mm_s, std::memory_order_relaxed);
			last_speed_mono_ns_.store(samples[i].received_monotonic_ns, std::memory_order_relaxed);
			const WheelSpeeds speeds{raw.left_mm_s, raw.right_mm_s};
			const VehicleTwist twist = forward_kinematics(speeds, track_width_m_.load(std::memory_order_relaxed));
			// Use the observed CAN inter-arrival interval, capped to prevent a
			// dropped/batched frame from creating a large integration jump.
			double dt = 0.0;
			const uint64_t previous_speed_monotonic_ns = previous_speed_monotonic_ns_;
			if (previous_speed_monotonic_ns > 0 &&
				samples[i].received_monotonic_ns > previous_speed_monotonic_ns) {
				dt = std::clamp((samples[i].received_monotonic_ns -
					previous_speed_monotonic_ns) / 1e9, 0.0, 0.05);
			}
			previous_speed_monotonic_ns_ = samples[i].received_monotonic_ns;
			odometry_integrate(odom_pose_, twist, dt);

			nav_msgs::msg::Odometry msg;
			msg.header.stamp = rclcpp::Time(receive_ros_ns, get_clock()->get_clock_type());
			msg.header.frame_id = "odom";
			msg.child_frame_id = "base_footprint";
			msg.pose.pose.position.x = odom_pose_.x;
			msg.pose.pose.position.y = odom_pose_.y;
			msg.pose.pose.orientation.z = std::sin(odom_pose_.theta * 0.5);
			msg.pose.pose.orientation.w = std::cos(odom_pose_.theta * 0.5);
			msg.twist.twist.linear.x = twist.v_x;
			msg.twist.twist.angular.z = twist.w_z;
			set_pose_covariance(msg);
			msg.twist.covariance[0] = 0.04;  // provisional, not hardware-calibrated
			msg.twist.covariance[35] = 0.09; // provisional, not hardware-calibrated
			msg.twist.covariance[7] = 1e6;
			msg.twist.covariance[14] = 1e6;
			msg.twist.covariance[21] = 1e6;
			msg.twist.covariance[28] = 1e6;
			publish_odom_raw(msg);
			break;
		}
		case protocol::CAN_ID_MOTOR_PWM: {
			protocol::TwoWheelPwm raw{};
			if (!protocol::decode_motor_pwm(frame, raw) ||
				std::abs(static_cast<int>(raw.left)) > 1000 ||
				std::abs(static_cast<int>(raw.right)) > 1000 ||
				!accept_sequence(1, raw.sequence, samples[i].received_monotonic_ns)) {
				frame_counts_[5].fetch_add(1, std::memory_order_relaxed);
				break;
			}
			frame_counts_[1].fetch_add(1, std::memory_order_relaxed);
			break;
		}
		case protocol::CAN_ID_IMU_ACCEL: {
			protocol::ImuAccelRaw raw{};
			if (!protocol::decode_imu_accel(frame, raw) || !accept_sequence(2, raw.sequence, samples[i].received_monotonic_ns)) {
				frame_counts_[5].fetch_add(1, std::memory_order_relaxed);
				break;
			}
			frame_counts_[2].fetch_add(1, std::memory_order_relaxed);
			const auto si = protocol::raw_to_si(raw);
			cached_accel_x_ = si.ax;
			cached_accel_y_ = si.ay;
			cached_accel_z_ = si.az;
			last_accel_received_monotonic_ns_ = samples[i].received_monotonic_ns;
			have_accel_ = true;
			break;
		}
		case protocol::CAN_ID_IMU_GYRO_TEMP: {
			protocol::ImuGyroTempRaw raw{};
			if (!protocol::decode_imu_gyro_temp(frame, raw) ||
				raw.temp_centi_c < -4000 || raw.temp_centi_c > 12500) {
				frame_counts_[5].fetch_add(1, std::memory_order_relaxed);
				break;
			}
			frame_counts_[3].fetch_add(1, std::memory_order_relaxed);
			const auto si = protocol::raw_to_si(raw);
			cached_imu_temperature_c_ = si.temperature_c;
			sensor_msgs::msg::Imu msg;
			msg.header.stamp = rclcpp::Time(receive_ros_ns, get_clock()->get_clock_type());
			msg.header.frame_id = "imu_link";
			const bool accel_fresh = have_accel_ &&
				monotonic_now_ns() - last_accel_received_monotonic_ns_ <= 20'000'000ULL;
			if (accel_fresh) {
				msg.linear_acceleration.x = cached_accel_x_;
				msg.linear_acceleration.y = cached_accel_y_;
				msg.linear_acceleration.z = cached_accel_z_;
				// Provisional variances; no device/noise calibration yet.
				msg.linear_acceleration_covariance[0] = 0.25;
				msg.linear_acceleration_covariance[4] = 0.25;
				msg.linear_acceleration_covariance[8] = 0.50;
			} else {
				msg.linear_acceleration_covariance[0] = -1.0;
			}
			msg.angular_velocity.x = si.gx;
			msg.angular_velocity.y = si.gy;
			msg.angular_velocity.z = si.gz;
			// Provisional variance after raw-scale conversion.
			msg.angular_velocity_covariance[0] = 0.01;
			msg.angular_velocity_covariance[4] = 0.01;
			msg.angular_velocity_covariance[8] = 0.02;
			msg.orientation_covariance[0] = -1.0; // QMI8658 provides no orientation
			publish_imu(msg);
			break;
		}
		case protocol::CAN_ID_SYS_STATUS: {
			protocol::SysStatus status{};
			if (!protocol::decode_sys_status(frame, status) ||
				(status.flags & ~protocol::SYS_FLAG_MASK) != 0 || status.gimbal_enabled > 1 ||
				status.estop_state > protocol::ESTOP_RELEASE ||
				(((status.flags & protocol::SYS_FLAG_FAULT) != 0) != (status.fault_code != 0)) ||
				status.battery_mv > MAX_BATTERY_MV ||
				(((status.flags & protocol::SYS_FLAG_BATTERY_VALID) != 0) !=
				 (status.battery_mv > 0))) {
				frame_counts_[5].fetch_add(1, std::memory_order_relaxed);
				break;
			}
			const bool mcu_estop_active = (status.flags & protocol::SYS_FLAG_ESTOP) != 0;
			const bool fault = (status.flags & protocol::SYS_FLAG_FAULT) != 0;
			const bool had_status = last_status_monotonic_ns_ != 0;
			// A reset is allowed to report its boot stop even if its status sequence
			// restarted behind the previous one. It cannot authorize any motion.
			const bool boot_stop = mcu_estop_active && status.estop_token == 0 &&
				status.estop_state == 0 && !fault;
			const bool reboot = had_status && boot_stop &&
				(last_estop_token_ != 0 || last_estop_state_ != 0 ||
				 !mcu_estop_active_.load(std::memory_order_relaxed));
			if (reboot) {
				sequence_seen_.fill(false);
				previous_speed_monotonic_ns_ = 0;
				have_accel_ = false;
				/* A reset ends any calibration session and invalidates the
				 * mirrored table; resync from the MCU before accepting sets. */
				calibration_active_.store(false, std::memory_order_release);
				session_ending_.store(false, std::memory_order_release);
				resync_requested_.store(true, std::memory_order_release);
			}
			if (!accept_sequence(3, status.sequence, samples[i].received_monotonic_ns)) {
				frame_counts_[5].fetch_add(1, std::memory_order_relaxed);
				break;
			}
			const bool pending = estop_release_pending_.load(std::memory_order_relaxed);
			const uint64_t release_sent_ns =
				last_estop_release_sent_monotonic_ns_.load(std::memory_order_relaxed);
			const bool matching_ack = pending && release_sequence_valid_ &&
				release_sent_ns > 0 && samples[i].received_monotonic_ns > release_sent_ns &&
				status.estop_token == release_sequence_ &&
				status.estop_state == protocol::ESTOP_RELEASE && !mcu_estop_active && !fault;
			// Any stop/fault that is not the exact acknowledgement of this
			// transaction opens a new epoch. Comparing against the frozen base
			// (token/state/fault captured when the transaction started) means a
			// status that merely repeats the pre-release state is not mistaken for
			// a new stop, while a genuinely newer one always is.
			const bool new_stop = reboot ||
				(pending && release_sequence_valid_ && !matching_ack &&
				 (mcu_estop_active || fault) &&
				 (status.estop_token != release_base_token_ ||
				  status.estop_state != release_base_state_ ||
				  (fault && status.fault_code != release_base_fault_))) ||
				(!pending && !estop_active_.load(std::memory_order_relaxed) &&
				 (mcu_estop_active || fault));
			if (new_stop) {
				latch_stop_epoch(system_now_ns());
				last_estop_release_attempt_ns_.store(0, std::memory_order_relaxed);
				last_estop_release_sent_monotonic_ns_.store(0, std::memory_order_relaxed);
			} else if (matching_ack) {
				estop_release_pending_.store(false, std::memory_order_relaxed);
				estop_release_authorized_.store(false, std::memory_order_relaxed);
				estop_release_failures_.store(0, std::memory_order_relaxed);
				release_sequence_valid_ = false;
				cached_vx_.store(0.0, std::memory_order_relaxed);
				cached_wz_.store(0.0, std::memory_order_relaxed);
				last_cmd_vel_ns_.store(0, std::memory_order_relaxed);
				command_accept_after_system_ns_ = system_now_ns();
			}
			frame_counts_[4].fetch_add(1, std::memory_order_relaxed);
			last_status_monotonic_ns_ = samples[i].received_monotonic_ns;
			last_status_mono_ns_.store(samples[i].received_monotonic_ns, std::memory_order_relaxed);
			last_estop_token_ = status.estop_token;
			last_estop_state_ = status.estop_state;
			last_status_ns_.store(receive_ros_ns, std::memory_order_relaxed);
			last_status_flags_.store(status.flags, std::memory_order_relaxed);
			last_fault_code_.store(status.fault_code, std::memory_order_relaxed);
			last_battery_mv_.store(status.battery_mv, std::memory_order_relaxed);
			const bool battery_valid = (status.flags & protocol::SYS_FLAG_BATTERY_VALID) != 0;
			last_battery_valid_.store(battery_valid, std::memory_order_relaxed);
			last_gimbal_enabled_.store(status.gimbal_enabled != 0, std::memory_order_relaxed);
			mcu_estop_active_.store(mcu_estop_active, std::memory_order_relaxed);

			sensor_msgs::msg::BatteryState battery;
			battery.header.stamp = rclcpp::Time(receive_ros_ns, get_clock()->get_clock_type());
			battery.header.frame_id = "base_link";
			battery.present = battery_valid;
			battery.voltage = battery_valid ? status.battery_mv / 1000.0f :
				std::numeric_limits<float>::quiet_NaN();
			battery.current = std::numeric_limits<float>::quiet_NaN();
			battery.charge = std::numeric_limits<float>::quiet_NaN();
			battery.capacity = std::numeric_limits<float>::quiet_NaN();
			battery.design_capacity = std::numeric_limits<float>::quiet_NaN();
			battery.percentage = std::numeric_limits<float>::quiet_NaN();
			battery.power_supply_status = sensor_msgs::msg::BatteryState::POWER_SUPPLY_STATUS_UNKNOWN;
			battery.power_supply_health = status.flags & protocol::SYS_FLAG_FAULT ?
				sensor_msgs::msg::BatteryState::POWER_SUPPLY_HEALTH_UNSPEC_FAILURE :
				sensor_msgs::msg::BatteryState::POWER_SUPPLY_HEALTH_UNKNOWN;
			battery.power_supply_technology = sensor_msgs::msg::BatteryState::POWER_SUPPLY_TECHNOLOGY_UNKNOWN;
			battery_pub_->publish(battery);
			break;
		}
		default:
			frame_counts_[5].fetch_add(1, std::memory_order_relaxed);
			break;
		}
	}
	check_calib_timeouts();
	maybe_start_sync();
}

void CanGatewayNode::can_tx_timer_callback()
{
	const uint64_t now_ns = monotonic_now_ns();
	if (!can_ready()) {
		std::lock_guard<std::mutex> lock(motion_mutex_);
		motion_test_lease_.lock(now_ns);
		motion_test_locked_.store(true, std::memory_order_release);
		motion_test_source_epoch_ns_.store(now_ns, std::memory_order_release);
		motion_test_source_epoch_system_ns_.store(system_now_ns(), std::memory_order_release);
		cached_vx_.store(0.0, std::memory_order_relaxed);
		cached_wz_.store(0.0, std::memory_order_relaxed);
		last_cmd_vel_ns_.store(0, std::memory_order_relaxed);
		return;
	}
	const int64_t last_ns = last_cmd_vel_ns_.load(std::memory_order_relaxed);
	const uint64_t status_ns = last_status_mono_ns_.load(std::memory_order_acquire);
	const bool status_fresh = status_ns > 0 && now_ns >= status_ns &&
		now_ns - status_ns <= 3'000'000'000ULL;
	const bool rx_fault = can_rx_fault_.load(std::memory_order_acquire);
	if (rx_fault || (last_status_monotonic_ns_ > 0 && !status_fresh)) {
		latch_stop_epoch(system_now_ns());
	}
	const bool fresh = last_ns > 0 && now_ns >= static_cast<uint64_t>(last_ns) &&
		now_ns - static_cast<uint64_t>(last_ns) <= static_cast<uint64_t>(CMD_TIMEOUT_NS);
	const bool estop = estop_active_.load(std::memory_order_acquire);
	const bool calib = calibration_active_.load(std::memory_order_acquire);
	// rx_timestamp_supported_ is diagnostics only: a missing RMW receive stamp
	// must not permanently block motion, the callbacks bound staleness instead.
	const bool safety_ok = !calib && !estop && status_fresh && !rx_fault &&
		!mcu_estop_active_.load(std::memory_order_relaxed) &&
		!estop_release_pending_.load(std::memory_order_relaxed) &&
		!(last_status_flags_.load(std::memory_order_relaxed) & protocol::SYS_FLAG_FAULT) &&
		calib_sync_done_atomic_.load(std::memory_order_relaxed);
	double v = 0.0;
	double w = 0.0;
	std::unique_lock<std::mutex> motion_lock(motion_mutex_);
	if (motion_test_lease_.tick(now_ns, safety_ok)) {
		motion_test_locked_.store(true, std::memory_order_release);
		motion_test_source_epoch_ns_.store(now_ns, std::memory_order_release);
		motion_test_source_epoch_system_ns_.store(system_now_ns(), std::memory_order_release);
		cached_vx_.store(0.0, std::memory_order_relaxed);
		cached_wz_.store(0.0, std::memory_order_relaxed);
		last_cmd_vel_ns_.store(0, std::memory_order_relaxed);
	}
	if (motion_test_lease_.state() == MotionTestLease::State::ACTIVE) {
		v = motion_test_lease_.vx();
		w = motion_test_lease_.wz();
	} else if (motion_test_lease_.state() == MotionTestLease::State::READY &&
		!motion_test_locked_.load(std::memory_order_acquire) && fresh && safety_ok) {
		v = cached_vx_.load(std::memory_order_relaxed);
		w = cached_wz_.load(std::memory_order_relaxed);
	}

	if (!calib) {
		protocol::MotorCommand cmd{};
		cmd.velocity_mm_s = static_cast<int16_t>(std::lround(v * 1000.0));
		cmd.omega_mrad_s = static_cast<int16_t>(std::lround(w * 1000.0));
		cmd.sequence = motor_sequence_.fetch_add(1, std::memory_order_relaxed);
		cmd.flags = protocol::CMD_FLAG_VALID;
		struct can_frame motor_frame = {};
		motor_frame.can_id = protocol::CAN_ID_MOTOR_CMD;
		motor_frame.can_dlc = protocol::encode_motor_command(motor_frame.data, cmd);
		if (!can_iface_.write(&motor_frame)) {
			const std::string write_error = can_iface_.get_last_error();
			motion_test_lease_.lock(now_ns);
			motion_test_locked_.store(true, std::memory_order_release);
			motion_test_source_epoch_ns_.store(now_ns, std::memory_order_release);
			motion_test_source_epoch_system_ns_.store(system_now_ns(), std::memory_order_release);
			cached_vx_.store(0.0, std::memory_order_relaxed);
			cached_wz_.store(0.0, std::memory_order_relaxed);
			last_cmd_vel_ns_.store(0, std::memory_order_relaxed);
			v = 0.0;
			w = 0.0;

			// Fail closed in software and make one immediate best-effort zero
			// write. If CAN is unavailable this cannot guarantee physical stop;
			// keep the lease locked and retry zero on the next TX timer tick.
			cmd.velocity_mm_s = 0;
			cmd.omega_mrad_s = 0;
			cmd.sequence = motor_sequence_.fetch_add(1, std::memory_order_relaxed);
			motor_frame.can_dlc = protocol::encode_motor_command(motor_frame.data, cmd);
			if (!can_iface_.write(&motor_frame)) {
				RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 1000,
					"CAN zero retry failed after write error (%s): %s",
					write_error.c_str(), can_iface_.get_last_error().c_str());
			} else {
				RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
					"CAN write error (0x101), sent zero retry: %s", write_error.c_str());
			}
		}
	}
	motion_lock.unlock();

	if (estop) {
		(void)send_estop(protocol::ESTOP_ENGAGE);
	} else if (estop_release_authorized_.load(std::memory_order_acquire)) {
		// Drive the whole release transaction from the timer, not only the
		// pending flag: arming a BOOT MCU emits an ENGAGE without a RELEASE, so
		// keying the retry on estop_release_pending_ would stall the handshake
		// until the operator pressed release a second time.
		request_estop_release();
	}
	if (calib) {
		/* 0x104 SESSION renews the 800 ms MCU calibration watchdog. */
		if (!session_ending_.load(std::memory_order_acquire) &&
			now_ns - last_session_keepalive_ns_.load(std::memory_order_relaxed) >= 200'000'000ULL) {
			const uint8_t seq = next_calib_sequence();
			if (send_calib_frame(protocol::CALIB_OP_SESSION, 0, 0, seq))
				last_session_keepalive_ns_.store(now_ns, std::memory_order_relaxed);
		}
		tx_tick_ = 4; /* re-send the gimbal target immediately after exit */
		return;
	}
	// 100Hz timer, 20Hz gimbal keepalive (target is held across command silence).
	if (++tx_tick_ >= 5) {
		tx_tick_ = 0;
		(void)send_gimbal_target();
		// Steering is only accepted while E-stop is engaged. The firmware
		// rejects 0x106 outside E-stop; sending only then keeps the bus quiet
		// and avoids a cached angle taking effect on the next stop.
		const bool estop_engaged = estop_active_.load(std::memory_order_relaxed) ||
			mcu_estop_active_.load(std::memory_order_relaxed) ||
			estop_release_pending_.load(std::memory_order_relaxed);
		if (estop_engaged && steer_cmd_seen_.load(std::memory_order_relaxed))
			(void)send_steer_target();
	}
}

bool CanGatewayNode::send_estop(uint8_t state)
{
	struct can_frame frame = {};
	frame.can_id = protocol::CAN_ID_ESTOP;
	frame.can_dlc = protocol::encode_estop(frame.data, state,
		state == protocol::ESTOP_RELEASE ? release_sequence_ :
		 estop_sequence_.load(std::memory_order_relaxed));
	return can_iface_.write(&frame);
}

void CanGatewayNode::request_estop_release()
{
	if (estop_active_.load(std::memory_order_acquire) ||
		!estop_release_authorized_.load(std::memory_order_acquire) ||
		can_rx_fault_.load(std::memory_order_acquire)) return;
	const uint64_t now_ns = monotonic_now_ns();
	const uint64_t status_ns = last_status_mono_ns_.load(std::memory_order_acquire);
	if (status_ns == 0 || now_ns < status_ns || now_ns - status_ns > 3'000'000'000ULL) return;
	// A MCU that has not armed this session reports BOOT and refuses every
	// release. Sending an engage while motion is latched is always safe, so the
	// gateway arms the session first and only mints the release token once the
	// MCU confirms the ENGAGED transaction it must be released from.
	if (!release_sequence_valid_) {
		if (last_estop_state_ != protocol::ESTOP_STATE_ENGAGED) {
			const uint64_t arm_ns = last_estop_release_attempt_ns_.load(std::memory_order_relaxed);
			if (arm_ns > 0 && now_ns >= arm_ns && now_ns - arm_ns < ESTOP_RELEASE_RETRY_NS)
				return;
			last_estop_release_attempt_ns_.store(now_ns, std::memory_order_relaxed);
			(void)send_estop(protocol::ESTOP_ENGAGE);
			return;
		}
		// Freeze the whole transaction base once. The token/state/fault observed
		// here are what every retry and the final ACK are compared against, so a
		// status frame arriving mid-transaction can never move the target and let
		// a release minted for an older stop match a newer one.
		release_base_token_ = last_estop_token_;
		release_base_state_ = last_estop_state_;
		release_base_fault_ = last_fault_code_.load(std::memory_order_relaxed);
		release_sequence_ = static_cast<uint8_t>(release_base_token_ + 1u);
		release_sequence_valid_ = true;
	}
	const uint64_t last_attempt_ns = last_estop_release_attempt_ns_.load(std::memory_order_relaxed);
	if (last_attempt_ns > 0 && now_ns >= last_attempt_ns &&
		now_ns - last_attempt_ns < ESTOP_RELEASE_RETRY_NS) {
		return;
	}
	last_estop_release_attempt_ns_.store(now_ns, std::memory_order_relaxed);
	if (send_estop(protocol::ESTOP_RELEASE)) {
		if (last_estop_release_sent_monotonic_ns_.load(std::memory_order_relaxed) == 0)
			last_estop_release_sent_monotonic_ns_.store(now_ns, std::memory_order_relaxed);
		estop_release_pending_.store(true, std::memory_order_release);
	} else {
		estop_release_failures_.fetch_add(1, std::memory_order_relaxed);
		RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 1000,
			"CAN write error (0x102 release): %s", can_iface_.get_last_error().c_str());
	}
}

bool CanGatewayNode::send_gimbal_target()
{
	if (calibration_active_.load(std::memory_order_acquire)) return true;
	protocol::GimbalCommand command{};
	command.pan_deg_x100 = gimbal_pan_deg_x100_.load(std::memory_order_relaxed);
	command.tilt_deg_x100 = gimbal_tilt_deg_x100_.load(std::memory_order_relaxed);
	command.enabled = gimbal_enabled_.load(std::memory_order_relaxed) ? 1 : 0;
	command.sequence = gimbal_sequence_.fetch_add(1, std::memory_order_relaxed);
	command.flags = GIMBAL_VALID;
	struct can_frame frame = {};
	frame.can_id = protocol::CAN_ID_GIMBAL_CMD;
	frame.can_dlc = protocol::encode_gimbal_command(frame.data, command);
	if (!can_iface_.write(&frame)) {
		RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
			"CAN write error (0x103): %s", can_iface_.get_last_error().c_str());
		return false;
	}
	return true;
}

bool CanGatewayNode::send_steer_target()
{
	if (calibration_active_.load(std::memory_order_acquire)) return true;
	protocol::SteerCommand command{};
	command.steer_deg_x100 = steer_deg_x100_.load(std::memory_order_relaxed);
	command.sequence = steer_sequence_.fetch_add(1, std::memory_order_relaxed);
	command.flags = protocol::CMD_FLAG_VALID;
	struct can_frame frame = {};
	frame.can_id = protocol::CAN_ID_STEER_CMD;
	frame.can_dlc = protocol::encode_steer_command(frame.data, command);
	if (!can_iface_.write(&frame)) {
		RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
			"CAN write error (0x106): %s", can_iface_.get_last_error().c_str());
		return false;
	}
	return true;
}

void CanGatewayNode::cmd_vel_callback(const geometry_msgs::msg::Twist::SharedPtr msg,
	const rclcpp::MessageInfo &info)
{
	const uint64_t now_ns = monotonic_now_ns();
	last_motion_source_ns_.store(now_ns, std::memory_order_release);
	std::lock_guard<std::mutex> motion_lock(motion_mutex_);
	const uint64_t lease_epoch = motion_test_source_epoch_ns_.load(std::memory_order_acquire);
	const int64_t lease_epoch_system_ns =
		motion_test_source_epoch_system_ns_.load(std::memory_order_acquire);
	const int64_t received_ns = rmw_receive_stamp(info);
	const int64_t system_ns = system_now_ns();
	const bool pre_epoch = received_ns > 0 && lease_epoch_system_ns > 0 &&
		received_ns <= lease_epoch_system_ns;
	if (pre_epoch || (lease_epoch != 0 && now_ns >= lease_epoch &&
		now_ns - lease_epoch < COMMAND_SETTLE_NS)) {
		cached_vx_.store(0.0, std::memory_order_relaxed);
		cached_wz_.store(0.0, std::memory_order_relaxed);
		last_cmd_vel_ns_.store(0, std::memory_order_relaxed);
		return;
	}
	if (motion_test_lease_.state() != MotionTestLease::State::READY ||
		motion_test_locked_.load(std::memory_order_acquire)) {
		cached_vx_.store(0.0, std::memory_order_relaxed);
		cached_wz_.store(0.0, std::memory_order_relaxed);
		last_cmd_vel_ns_.store(0, std::memory_order_relaxed);
		return;
	}
	// Two ordering strategies, chosen by what the RMW actually provides:
	//  - with a receive stamp: a command must be strictly newer than the last
	//    stop epoch and no older than CMD_TIMEOUT_NS;
	//  - without one: a command is accepted only after the bus has been quiet
	//    for COMMAND_SETTLE_NS since that epoch, which drops whatever was
	//    already queued in the middleware without needing to order it.
	const bool stamped = received_ns > 0;
	if (stamped && received_ns <= system_ns)
		rx_timestamp_supported_.store(true, std::memory_order_relaxed);
	bool stale_unstamped = false;
	if (!stamped) {
		const uint64_t settle_epoch = estop_stop_epoch_monotonic_ns_.load(std::memory_order_acquire);
		stale_unstamped = settle_epoch != 0 && now_ns >= settle_epoch &&
			now_ns - settle_epoch < COMMAND_SETTLE_NS;
	}
	const bool stale = stamped ?
		(received_ns <= command_accept_after_system_ns_ || received_ns > system_ns ||
		 system_ns - received_ns > CMD_TIMEOUT_NS) : stale_unstamped;
	if (calibration_active_.load(std::memory_order_acquire)) {
		cached_vx_.store(0.0, std::memory_order_relaxed);
		cached_wz_.store(0.0, std::memory_order_relaxed);
		last_cmd_vel_ns_.store(0, std::memory_order_relaxed);
		return;
	}
	if (estop_active_.load(std::memory_order_relaxed) ||
		estop_release_pending_.load(std::memory_order_relaxed) ||
		mcu_estop_active_.load(std::memory_order_relaxed) ||
		can_rx_fault_.load(std::memory_order_acquire) ||
		last_status_mono_ns_.load(std::memory_order_acquire) == 0 ||
		now_ns < last_status_mono_ns_.load(std::memory_order_acquire) ||
		now_ns - last_status_mono_ns_.load(std::memory_order_acquire) > 3'000'000'000ULL ||
		(last_status_flags_.load(std::memory_order_relaxed) & protocol::SYS_FLAG_FAULT) ||
		stale) {
		cached_vx_.store(0.0, std::memory_order_relaxed);
		cached_wz_.store(0.0, std::memory_order_relaxed);
		last_cmd_vel_ns_.store(0, std::memory_order_relaxed);
		return;
	}
	const double v = msg->linear.x;
	const double omega = msg->angular.z;
	const double steer_limit_deg = omega >= 0.0 ? steer_max_deg_.load(std::memory_order_relaxed)
						    : -steer_min_deg_.load(std::memory_order_relaxed);
	const double max_omega = std::abs(v) < MIN_ACKERMANN_SPEED_M_S ? 0.0 :
		std::abs(v) * std::tan(steer_limit_deg * DEG_TO_RAD) /
		wheelbase_m_.load(std::memory_order_relaxed);
	if (msg->linear.y != 0.0 || msg->linear.z != 0.0 || msg->angular.x != 0.0 ||
		msg->angular.y != 0.0 || !valid_command_input(v, 2.0) ||
		!valid_command_input(omega, 3.0) || (max_omega == 0.0 && omega != 0.0) ||
		(max_omega > 0.0 && std::abs(omega) > max_omega)) {
		RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
			"Rejecting unsupported, non-finite, out-of-range, or Ackermann-infeasible cmd_vel");
		cached_vx_.store(0.0, std::memory_order_relaxed);
		cached_wz_.store(0.0, std::memory_order_relaxed);
		last_cmd_vel_ns_.store(0, std::memory_order_relaxed);
		return;
	}
	cached_vx_.store(msg->linear.x, std::memory_order_relaxed);
	cached_wz_.store(msg->angular.z, std::memory_order_relaxed);
	last_cmd_vel_ns_.store(static_cast<int64_t>(now_ns), std::memory_order_relaxed);
}

void CanGatewayNode::latch_stop_epoch(int64_t system_ns)
{
	// One place decides that the robot is in a stop/fault epoch: motion is
	// latched off, every release authorization minted earlier is revoked, and
	// the instant is recorded so a queued /emergency_stop message is rejected.
	estop_release_authorized_.store(false, std::memory_order_release);
	estop_release_pending_.store(false, std::memory_order_release);
	release_sequence_valid_ = false;
	cached_vx_.store(0.0, std::memory_order_relaxed);
	cached_wz_.store(0.0, std::memory_order_relaxed);
	last_cmd_vel_ns_.store(0, std::memory_order_relaxed);
	const int64_t previous = estop_stop_epoch_system_ns_.load(std::memory_order_relaxed);
	if (system_ns > previous) estop_stop_epoch_system_ns_.store(system_ns, std::memory_order_release);
	const uint64_t now_monotonic = monotonic_now_ns();
	if (now_monotonic > estop_stop_epoch_monotonic_ns_.load(std::memory_order_relaxed))
		estop_stop_epoch_monotonic_ns_.store(now_monotonic, std::memory_order_release);
	if (!estop_active_.exchange(true, std::memory_order_relaxed))
		estop_sequence_.fetch_add(1, std::memory_order_relaxed);
}

void CanGatewayNode::estop_callback(const std_msgs::msg::Bool::SharedPtr msg,
	const rclcpp::MessageInfo &info)
{
	const bool engage = msg->data;
	const int64_t received_ns = rmw_receive_stamp(info);
	const int64_t system_ns = system_now_ns();
	if (received_ns > 0 && received_ns <= system_ns)
		rx_timestamp_supported_.store(true, std::memory_order_relaxed);
	const bool previous = estop_active_.load(std::memory_order_relaxed);
	if (engage) {
		latch_stop_epoch(system_ns);
		steer_cmd_seen_.store(false, std::memory_order_relaxed);
		last_estop_release_attempt_ns_.store(0, std::memory_order_relaxed);
		last_estop_release_sent_monotonic_ns_.store(0, std::memory_order_relaxed);
		// Keep the engage request sequence fixed throughout this stop event.
		if (!send_estop(protocol::ESTOP_ENGAGE)) {
			RCLCPP_ERROR(get_logger(), "CAN write error (0x102): %s",
				can_iface_.get_last_error().c_str());
		}
		return;
	}
	if (can_rx_fault_.load(std::memory_order_acquire) ||
		estop_release_pending_.load(std::memory_order_relaxed)) return;
	// A release must be newer than the stop/fault epoch it would clear.
	// Reliable QoS with KeepLast(1) still delivers messages that were queued
	// before a MCU fault or a bus loss. With a receive stamp that is exact
	// ordering; without one the release must arrive outside the settle window
	// that follows the epoch, so an already-queued message is still refused.
	if (received_ns > 0) {
		const int64_t stop_epoch_ns = estop_stop_epoch_system_ns_.load(std::memory_order_acquire);
		if (received_ns <= stop_epoch_ns) {
			RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
				"Discarding stale /emergency_stop release received before the current stop epoch");
			return;
		}
	} else {
		const uint64_t now_ns = monotonic_now_ns();
		const uint64_t settle_epoch = estop_stop_epoch_monotonic_ns_.load(std::memory_order_acquire);
		if (settle_epoch != 0 && now_ns >= settle_epoch && now_ns - settle_epoch < COMMAND_SETTLE_NS) {
			RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
				"Refusing /emergency_stop release inside the post-stop settle window "
				"(no RMW receive timestamp to order it)");
			return;
		}
	}
	if (!previous && !mcu_estop_active_.load(std::memory_order_relaxed)) return;
	estop_active_.store(false, std::memory_order_relaxed);
	steer_cmd_seen_.store(false, std::memory_order_relaxed);
	estop_release_authorized_.store(true, std::memory_order_release);
	estop_release_pending_.store(true, std::memory_order_release);
	release_sequence_valid_ = false;
	cached_vx_.store(0.0, std::memory_order_relaxed);
	cached_wz_.store(0.0, std::memory_order_relaxed);
	last_cmd_vel_ns_.store(0, std::memory_order_relaxed);
	last_estop_release_attempt_ns_.store(0, std::memory_order_relaxed);
	last_estop_release_sent_monotonic_ns_.store(0, std::memory_order_relaxed);
	request_estop_release();
}

void CanGatewayNode::gimbal_callback(const geometry_msgs::msg::Vector3::SharedPtr msg)
{
	// /gimbal_cmd: x=pan degrees, y=tilt degrees, z=enable (0/1).
	if (calibration_active_.load(std::memory_order_acquire)) return;
	const double pan_min = pan_min_deg_.load(std::memory_order_relaxed);
	const double pan_max = pan_max_deg_.load(std::memory_order_relaxed);
	const double tilt_min = tilt_min_deg_.load(std::memory_order_relaxed);
	const double tilt_max = tilt_max_deg_.load(std::memory_order_relaxed);
	if (!valid_command_input(msg->x, 90.0) || !valid_command_input(msg->y, 90.0) ||
		msg->x < pan_min || msg->x > pan_max ||
		msg->y < tilt_min || msg->y > tilt_max ||
		!std::isfinite(msg->z) || (msg->z != 0.0 && msg->z != 1.0)) {
		RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
			"Rejecting invalid /gimbal_cmd; retaining last safe target");
		return;
	}
	gimbal_pan_deg_x100_.store(static_cast<int16_t>(std::lround(msg->x * 100.0)),
		std::memory_order_relaxed);
	gimbal_tilt_deg_x100_.store(static_cast<int16_t>(std::lround(msg->y * 100.0)),
		std::memory_order_relaxed);
	gimbal_enabled_.store(msg->z == 1.0, std::memory_order_relaxed);
}

void CanGatewayNode::steer_callback(const std_msgs::msg::Float32::SharedPtr msg)
{
	if (calibration_active_.load(std::memory_order_acquire)) return;
	const bool estop_engaged = estop_active_.load(std::memory_order_acquire) ||
		mcu_estop_active_.load(std::memory_order_acquire) ||
		estop_release_pending_.load(std::memory_order_acquire);
	if (!estop_engaged) {
		RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
			"Rejecting /steer_cmd outside E-stop; 0x101 owns steering while driving");
		return;
	}
	const double lo = steer_min_deg_.load(std::memory_order_relaxed);
	const double hi = steer_max_deg_.load(std::memory_order_relaxed);
	if (!valid_command_input(msg->data, 90.0) || msg->data < lo || msg->data > hi) {
		RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
			"Rejecting invalid /steer_cmd; retaining last safe E-stop target");
		return;
	}
	steer_deg_x100_.store(static_cast<int16_t>(std::lround(msg->data * 100.0)),
		std::memory_order_relaxed);
	steer_cmd_seen_.store(true, std::memory_order_release);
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

void CanGatewayNode::publish_joint_states()
{
	if (!joint_state_pub_) return;
	sensor_msgs::msg::JointState msg;
	msg.header.stamp = now();
	msg.name = {"steering_left_joint", "steering_right_joint"};
	msg.position.resize(2, 0.0);
	const double v = cached_vx_.load(std::memory_order_relaxed);
	const double w = cached_wz_.load(std::memory_order_relaxed);
	const bool estop_engaged = estop_active_.load(std::memory_order_relaxed) ||
		mcu_estop_active_.load(std::memory_order_relaxed) ||
		estop_release_pending_.load(std::memory_order_relaxed);
	if (estop_engaged && steer_cmd_seen_.load(std::memory_order_relaxed)) {
		msg.position[0] = static_cast<double>(
			steer_deg_x100_.load(std::memory_order_relaxed)) * 0.01 * DEG_TO_RAD;
		msg.position[1] = msg.position[0];
	} else if (std::abs(v) >= 0.02 && std::isfinite(v) && std::isfinite(w)) {
		// The MCU applies δ=atan(ω*wheelbase/v) and clamps to calibrated limits.
		const double delta = std::atan(w * wheelbase_m_.load(std::memory_order_relaxed) / v);
		const double lo = steer_min_deg_.load(std::memory_order_relaxed) * DEG_TO_RAD;
		const double hi = steer_max_deg_.load(std::memory_order_relaxed) * DEG_TO_RAD;
		msg.position[0] = std::clamp(delta, lo, hi);
		msg.position[1] = msg.position[0];
	}
	joint_state_pub_->publish(msg);
}

void CanGatewayNode::publish_diagnostics()
{
	uint64_t rates[8]{};
	for (int i = 0; i < 8; ++i) {
		const uint64_t current = frame_counts_[i].load(std::memory_order_relaxed);
		rates[i] = current - prev_counts_[i];
		prev_counts_[i] = current;
	}
	const int64_t now_ns = now().nanoseconds();
	const int64_t status_ns = last_status_ns_.load(std::memory_order_relaxed);
	const int64_t rx_ns = last_can_rx_ns_.load(std::memory_order_relaxed);
	const double status_age = status_ns > 0 ? (now_ns - status_ns) / 1e9 : -1.0;
	const double rx_age = rx_ns > 0 ? (now_ns - rx_ns) / 1e9 : -1.0;

	diagnostic_msgs::msg::DiagnosticArray diag;
	diag.header.stamp = now();
	auto rate_status = [&](const char *name, int index, uint64_t minimum, const char *desc) {
		diagnostic_msgs::msg::DiagnosticStatus status;
		status.name = name;
		status.level = rates[index] >= minimum ? diagnostic_msgs::msg::DiagnosticStatus::OK :
			diagnostic_msgs::msg::DiagnosticStatus::WARN;
		status.message = std::string(desc) + ": " + std::to_string(rates[index]) + " Hz";
		return status;
	};
	diag.status.push_back(rate_status("CAN 0x201 Speeds", 0, 50, "Rear wheel speeds"));
	diag.status.push_back(rate_status("CAN 0x202 PWM", 1, 2, "Rear wheel PWM"));
	diag.status.push_back(rate_status("CAN 0x203 Accel", 2, 50, "Accelerometer"));
	diag.status.push_back(rate_status("CAN 0x204 Gyro+Temp", 3, 50, "Gyroscope"));
	{
		diagnostic_msgs::msg::DiagnosticStatus status;
		status.name = "CAN 0x205 Status+Battery";
		status.values.push_back(diagnostic_msgs::msg::KeyValue().set__key("rate_hz")
			.set__value(std::to_string(rates[4])));
		status.values.push_back(diagnostic_msgs::msg::KeyValue().set__key("battery_valid")
			.set__value(last_battery_valid_.load(std::memory_order_relaxed) ? "true" : "false"));
		status.values.push_back(diagnostic_msgs::msg::KeyValue().set__key("battery_mV")
			.set__value(std::to_string(last_battery_mv_.load(std::memory_order_relaxed))));
		status.values.push_back(diagnostic_msgs::msg::KeyValue().set__key("gimbal_enabled")
			.set__value(last_gimbal_enabled_.load(std::memory_order_relaxed) ? "true" : "false"));
		status.values.push_back(diagnostic_msgs::msg::KeyValue().set__key("battery_low_flag")
			.set__value("not provided by 0x205; low-battery is not inferred"));
		status.level = status_age < 0 ? diagnostic_msgs::msg::DiagnosticStatus::STALE :
			(status_age > 3.0 ? diagnostic_msgs::msg::DiagnosticStatus::ERROR :
			 diagnostic_msgs::msg::DiagnosticStatus::OK);
		status.message = status_age < 0 ? "No status frame received" :
			(status_age > 3.0 ? "Status frame stale (>3s)" : "Status frame current");
		diag.status.push_back(status);
	}
	{
		diagnostic_msgs::msg::DiagnosticStatus status;
		status.name = "STM32 System Status";
		status.values.push_back(diagnostic_msgs::msg::KeyValue().set__key("flags")
			.set__value(std::to_string(last_status_flags_.load(std::memory_order_relaxed))));
		status.values.push_back(diagnostic_msgs::msg::KeyValue().set__key("fault_code")
			.set__value(std::to_string(last_fault_code_.load(std::memory_order_relaxed))));
		status.level = (last_status_flags_.load(std::memory_order_relaxed) & protocol::SYS_FLAG_FAULT) ?
			diagnostic_msgs::msg::DiagnosticStatus::ERROR : diagnostic_msgs::msg::DiagnosticStatus::OK;
		status.message = status.level == diagnostic_msgs::msg::DiagnosticStatus::ERROR ?
			"STM32 reports a fault" : "No STM32 fault reported";
		diag.status.push_back(status);
	}
	{
		diagnostic_msgs::msg::DiagnosticStatus status;
		status.name = "Emergency Stop";
		const bool requested = estop_active_.load(std::memory_order_relaxed);
		const bool mcu_active = mcu_estop_active_.load(std::memory_order_relaxed);
		const bool release_pending = estop_release_pending_.load(std::memory_order_relaxed);
		const uint64_t release_failures = estop_release_failures_.load(std::memory_order_relaxed);
		status.values.push_back(diagnostic_msgs::msg::KeyValue().set__key("requested")
			.set__value(requested ? "engaged" : "released"));
		status.values.push_back(diagnostic_msgs::msg::KeyValue().set__key("mcu_active")
			.set__value(mcu_active ? "true" : "false"));
		status.values.push_back(diagnostic_msgs::msg::KeyValue().set__key("release_pending")
			.set__value(release_pending ? "true" : "false"));
		status.values.push_back(diagnostic_msgs::msg::KeyValue().set__key("release_write_failures")
			.set__value(std::to_string(release_failures)));
		status.level = (requested || mcu_active || release_pending || release_failures > 0) ?
			diagnostic_msgs::msg::DiagnosticStatus::WARN :
			diagnostic_msgs::msg::DiagnosticStatus::OK;
		status.message = requested ? "E-stop requested" :
			(mcu_active ? "MCU still reports E-stop active" :
			 (release_pending ? "Waiting for MCU release acknowledgement" :
			  (release_failures ? "E-stop release CAN write failed" : "E-stop released")));
		diag.status.push_back(status);
	}
	{
		diagnostic_msgs::msg::DiagnosticStatus status;
		status.name = "CAN Ring Buffer";
		status.values.push_back(diagnostic_msgs::msg::KeyValue().set__key("drops_per_sec")
			.set__value(std::to_string(rates[6])));
		status.values.push_back(diagnostic_msgs::msg::KeyValue().set__key("invalid_per_sec")
			.set__value(std::to_string(rates[5])));
		status.level = (rates[6] || rates[5]) ? diagnostic_msgs::msg::DiagnosticStatus::WARN :
			diagnostic_msgs::msg::DiagnosticStatus::OK;
		status.message = rates[6] || rates[5] ? "Frames dropped or rejected" : "No drops/rejections";
		diag.status.push_back(status);
	}
	{
		diagnostic_msgs::msg::DiagnosticStatus status;
		status.name = "CAN Bus";
		status.values.push_back(diagnostic_msgs::msg::KeyValue().set__key("total_fps")
			.set__value(std::to_string(rates[7])));
		status.values.push_back(diagnostic_msgs::msg::KeyValue().set__key("last_rx_age_s")
			.set__value(std::to_string(rx_age)));
		status.level = rx_age < 0 ? diagnostic_msgs::msg::DiagnosticStatus::STALE :
			(rx_age > 1.0 ? diagnostic_msgs::msg::DiagnosticStatus::ERROR :
			 (rates[7] < 200 ? diagnostic_msgs::msg::DiagnosticStatus::WARN :
			 diagnostic_msgs::msg::DiagnosticStatus::OK));
		status.message = rx_age < 0 ? "No CAN data received" :
			(rx_age > 1.0 ? "CAN bus silent (>1s)" :
			 (rates[7] < 200 ? "Low CAN frame rate" : "CAN bus active"));
		diag.status.push_back(status);
	}
	{
		diagnostic_msgs::msg::DiagnosticStatus status;
		status.name = "Calibration";
		const bool active = calibration_active_.load(std::memory_order_relaxed);
		const bool synced = calib_sync_done_atomic_.load(std::memory_order_relaxed);
		const uint64_t reply_ns = last_calib_reply_ns_.load(std::memory_order_relaxed);
		const double reply_age = reply_ns > 0 ?
			(monotonic_now_ns() - reply_ns) / 1e9 : -1.0;
		status.values.push_back(diagnostic_msgs::msg::KeyValue().set__key("session_active")
			.set__value(active ? "true" : "false"));
		status.values.push_back(diagnostic_msgs::msg::KeyValue().set__key("synced")
			.set__value(synced ? "true" : "false"));
		status.values.push_back(diagnostic_msgs::msg::KeyValue().set__key("last_result")
			.set__value(std::to_string(last_calib_result_.load(std::memory_order_relaxed))));
		status.values.push_back(diagnostic_msgs::msg::KeyValue().set__key("last_reply_age_s")
			.set__value(std::to_string(reply_age)));
		status.level = active ? diagnostic_msgs::msg::DiagnosticStatus::OK :
			(synced ? diagnostic_msgs::msg::DiagnosticStatus::OK :
			 diagnostic_msgs::msg::DiagnosticStatus::STALE);
		status.message = active ? "Calibration session active (wheels locked)" :
			(synced ? "Calibration synced" : "Calibration sync pending");
		diag.status.push_back(status);
	}
	diag_pub_->publish(diag);
	RCLCPP_INFO(get_logger(), "diag: speed=%lu PWM=%lu accel=%lu gyro=%lu status=%lu total=%lu drop=%lu invalid=%lu",
		rates[0], rates[1], rates[2], rates[3], rates[4], rates[7], rates[6], rates[5]);
}

// ---------------------------------------------------------------------------
// Runtime calibration (protocol v5)
// ---------------------------------------------------------------------------

int CanGatewayNode::calib_param_index(const std::string &name) const
{
	const auto &defs = calib_param_defs();
	for (std::size_t i = 0; i < CALIB_PARAM_COUNT; ++i) {
		if (name == defs[i].name) return static_cast<int>(i);
	}
	return -1;
}

double CanGatewayNode::get_calib_param(const CalibValues &v, std::size_t index) const
{
	if (index < 18) {
		const int axis = 1 + static_cast<int>(index / 6);
		switch (index % 6) {
		case 0: return v.center_us[axis];
		case 1: return v.min_us[axis];
		case 2: return v.max_us[axis];
		case 3: return v.us_per_deg[axis];
		case 4: return v.min_deg[axis];
		default: return v.max_deg[axis];
		}
	}
	switch (index) {
	case 18: return v.wheel_diameter_mm;
	case 19: return v.gear_ratio;
	case 20: return v.encoder_lines;
	case 21: return v.wheelbase_mm;
	case 22: return v.track_width_mm;
	default: return 0.0;
	}
}

void CanGatewayNode::set_calib_param(CalibValues &v, std::size_t index, double value) const
{
	if (index < 18) {
		const int axis = 1 + static_cast<int>(index / 6);
		switch (index % 6) {
		case 0: v.center_us[axis] = value; break;
		case 1: v.min_us[axis] = value; break;
		case 2: v.max_us[axis] = value; break;
		case 3: v.us_per_deg[axis] = value; break;
		case 4: v.min_deg[axis] = value; break;
		default: v.max_deg[axis] = value; break;
		}
		return;
	}
	switch (index) {
	case 18: v.wheel_diameter_mm = value; break;
	case 19: v.gear_ratio = value; break;
	case 20: v.encoder_lines = value; break;
	case 21: v.wheelbase_mm = value; break;
	case 22: v.track_width_mm = value; break;
	default: break;
	}
}

int32_t CanGatewayNode::calib_to_raw(std::size_t index, double value) const
{
	if (index < 18) {
		switch (index % 6) {
		case 0: case 1: case 2: return static_cast<int32_t>(std::llround(value));
		default: return static_cast<int32_t>(std::llround(value * 100.0));
		}
	}
	if (index == 20) return static_cast<int32_t>(std::llround(value));
	return static_cast<int32_t>(std::llround(value * 100.0));
}

double CanGatewayNode::calib_from_raw(std::size_t index, int32_t raw) const
{
	if (index < 18) {
		switch (index % 6) {
		case 0: case 1: case 2: return static_cast<double>(raw);
		default: return raw / 100.0;
		}
	}
	if (index == 20) return static_cast<double>(raw);
	return raw / 100.0;
}

void CanGatewayNode::update_geometry_from_calib()
{
	track_width_m_.store(calib_.track_width_mm / 1000.0, std::memory_order_relaxed);
	wheelbase_m_.store(calib_.wheelbase_mm / 1000.0, std::memory_order_relaxed);
	steer_min_deg_.store(calib_.min_deg[3], std::memory_order_relaxed);
	steer_max_deg_.store(calib_.max_deg[3], std::memory_order_relaxed);
	steer_center_us_.store(static_cast<int>(std::llround(calib_.center_us[3])),
		std::memory_order_relaxed);
	pan_min_deg_.store(calib_.min_deg[2], std::memory_order_relaxed);
	pan_max_deg_.store(calib_.max_deg[2], std::memory_order_relaxed);
	tilt_min_deg_.store(calib_.min_deg[1], std::memory_order_relaxed);
	tilt_max_deg_.store(calib_.max_deg[1], std::memory_order_relaxed);
}

bool CanGatewayNode::validate_calib(const CalibValues &v, std::string &reason) const
{
	auto fail = [&](const std::string &msg) { reason = msg; return false; };
	for (int axis = 1; axis <= 3; ++axis) {
		const char *name = axis == 1 ? "tilt" : (axis == 2 ? "pan" : "steer");
		const double center = v.center_us[axis];
		const double min_us = v.min_us[axis];
		const double max_us = v.max_us[axis];
		const double usp = v.us_per_deg[axis];
		const double min_deg = v.min_deg[axis];
		const double max_deg = v.max_deg[axis];
		if (!std::isfinite(center) || !std::isfinite(min_us) || !std::isfinite(max_us) ||
			!std::isfinite(usp) || !std::isfinite(min_deg) || !std::isfinite(max_deg))
			return fail(std::string(name) + ": non-finite value");
		if (!is_integer_like(center) || !is_integer_like(min_us) || !is_integer_like(max_us))
			return fail(std::string(name) + ": pulse widths must be whole microseconds");
		if (min_us < 500.0 || max_us > 2500.0 || min_us >= max_us)
			return fail(std::string(name) + ": require 500 <= min_us < max_us <= 2500");
		if (center < min_us + 20.0 || center > max_us - 20.0)
			return fail(std::string(name) + ": center_us must be at least 20 us inside [min_us,max_us]");
		if (std::fabs(usp) < 5.0 || std::fabs(usp) > 300.0)
			return fail(std::string(name) + ": |us_per_deg| must be 5..300 (sign selects direction)");
		if (min_deg < -90.0 || min_deg > -1.0 || max_deg < 1.0 || max_deg > 90.0)
			return fail(std::string(name) + ": require min_deg in [-90,-1] and max_deg in [1,90]");
	}
	if (!std::isfinite(v.wheel_diameter_mm) || v.wheel_diameter_mm < 10.0 || v.wheel_diameter_mm > 500.0)
		return fail("chassis.wheel_diameter_mm must be 10..500");
	if (!std::isfinite(v.gear_ratio) || v.gear_ratio < 1.0 || v.gear_ratio > 1000.0)
		return fail("chassis.gear_ratio must be 1..1000");
	if (!is_integer_like(v.encoder_lines) || v.encoder_lines < 1.0 || v.encoder_lines > 1000.0)
		return fail("chassis.encoder_lines must be an integer in 1..1000");
	if (!std::isfinite(v.wheelbase_mm) || v.wheelbase_mm < 10.0 || v.wheelbase_mm > 2000.0)
		return fail("chassis.wheelbase_mm must be 10..2000");
	if (!std::isfinite(v.track_width_mm) || v.track_width_mm < 10.0 || v.track_width_mm > 2000.0)
		return fail("chassis.track_width_mm must be 10..2000");
	return true;
}

bool CanGatewayNode::idle_safe() const
{
	const uint64_t now_ns = monotonic_now_ns();
	const uint64_t status_ns = last_status_mono_ns_.load(std::memory_order_relaxed);
	if (status_ns == 0 || now_ns < status_ns || now_ns - status_ns > 3'000'000'000ULL) return false;
	const uint64_t speed_ns = last_speed_mono_ns_.load(std::memory_order_relaxed);
	if (speed_ns == 0 || now_ns < speed_ns || now_ns - speed_ns > 500'000'000ULL) return false;
	if (std::abs(static_cast<int>(last_left_mm_s_.load(std::memory_order_relaxed))) > 20 ||
		std::abs(static_cast<int>(last_right_mm_s_.load(std::memory_order_relaxed))) > 20)
		return false;
	const int64_t cmd_ns = last_cmd_vel_ns_.load(std::memory_order_relaxed);
	const bool cmd_stale = cmd_ns == 0 ||
		now_ns > static_cast<uint64_t>(cmd_ns) + 200'000'000ULL;
	const bool cmd_zero = std::abs(cached_vx_.load(std::memory_order_relaxed)) < 1e-9 &&
		std::abs(cached_wz_.load(std::memory_order_relaxed)) < 1e-9;
	return cmd_stale || cmd_zero || estop_active_.load(std::memory_order_relaxed) ||
		mcu_estop_active_.load(std::memory_order_relaxed);
}

std::string CanGatewayNode::motion_test_precheck() const
{
	const uint64_t now_ns = monotonic_now_ns();
	const uint64_t status_ns = last_status_mono_ns_.load(std::memory_order_acquire);
	const uint64_t speed_ns = last_speed_mono_ns_.load(std::memory_order_acquire);
	if (!can_ready()) return "CAN interface is unavailable";
	if (calibration_active_.load(std::memory_order_acquire)) return "calibration session is active";
	if (!calib_sync_done_atomic_.load(std::memory_order_acquire)) return "calibration sync is incomplete";
	if (estop_active_.load(std::memory_order_acquire) || mcu_estop_active_.load(std::memory_order_acquire) ||
		estop_release_pending_.load(std::memory_order_acquire)) return "E-stop is active or release is pending";
	if (can_rx_fault_.load(std::memory_order_acquire)) return "CAN receive fault is active";
	if (last_status_flags_.load(std::memory_order_acquire) & protocol::SYS_FLAG_FAULT)
		return "STM32 fault is active";
	if (status_ns == 0 || now_ns < status_ns || now_ns - status_ns > 3'000'000'000ULL)
		return "STM32 status is missing or stale";
	if (speed_ns == 0 || now_ns < speed_ns || now_ns - speed_ns > 500'000'000ULL)
		return "wheel speed feedback is missing or stale";
	if (std::abs(static_cast<int>(last_left_mm_s_.load(std::memory_order_relaxed))) > 20 ||
		std::abs(static_cast<int>(last_right_mm_s_.load(std::memory_order_relaxed))) > 20)
		return "wheels are not stationary";
	const uint64_t source_ns = last_motion_source_ns_.load(std::memory_order_acquire);
	if (source_ns != 0 && (now_ns < source_ns || now_ns - source_ns < MotionTestLease::MIN_RESET_QUIET_NS))
		return "/cmd_vel activity has not been quiet for one second";
	if (!get_publishers_info_by_topic("/cmd_vel").empty())
		return "stop all /cmd_vel publishers before acquiring the motion-test lease";
	return {};
}

void CanGatewayNode::declare_calibration_parameters()
{
	const auto &defs = calib_param_defs();
	for (std::size_t i = 0; i < CALIB_PARAM_COUNT; ++i) {
		const double value = get_calib_param(calib_, i);
		if (defs[i].is_double) declare_parameter(defs[i].name, value);
		else declare_parameter(defs[i].name, static_cast<int64_t>(std::llround(value)));
	}
	const auto overrides = get_node_parameters_interface()->get_parameter_overrides();
	for (std::size_t i = 0; i < CALIB_PARAM_COUNT; ++i) {
		const auto &d = defs[i];
		const auto p = get_parameter(d.name);
		set_calib_param(calib_, i, d.is_double ? p.as_double() : static_cast<double>(p.as_int()));
		calib_host_override_[i] = overrides.find(d.name) != overrides.end();
	}
	std::string reason;
	if (!validate_calib(calib_, reason)) {
		throw std::runtime_error("Invalid calibration parameter: " + reason);
	}
	update_geometry_from_calib();
	param_cb_handle_ = add_on_set_parameters_callback(
		std::bind(&CanGatewayNode::on_set_parameters, this, std::placeholders::_1));
}

rcl_interfaces::msg::SetParametersResult CanGatewayNode::on_set_parameters(
	const std::vector<rclcpp::Parameter> &params)
{
	std::lock_guard<std::recursive_mutex> calibration_lock(calib_mutex_);
	rcl_interfaces::msg::SetParametersResult result;
	result.successful = true;
	if (calib_internal_change_) {
		for (const auto &p : params) {
			const int idx = calib_param_index(p.get_name());
			if (idx < 0) continue;
			const auto &d = calib_param_defs()[idx];
			set_calib_param(calib_, static_cast<std::size_t>(idx),
				d.is_double ? p.as_double() : static_cast<double>(p.as_int()));
		}
		update_geometry_from_calib();
		return result;
	}
	CalibValues candidate = calib_;
	std::vector<std::size_t> changed;
	for (const auto &p : params) {
		const int idx = calib_param_index(p.get_name());
		if (idx < 0) continue;
		const auto &d = calib_param_defs()[idx];
		if (d.is_double && p.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE) {
			result.successful = false;
			result.reason = std::string(d.name) + " must be a double";
			return result;
		}
		if (!d.is_double && p.get_type() != rclcpp::ParameterType::PARAMETER_INTEGER) {
			result.successful = false;
			result.reason = std::string(d.name) + " must be an integer";
			return result;
		}
		const double value = d.is_double ? p.as_double() : static_cast<double>(p.as_int());
		if (std::fabs(get_calib_param(calib_, static_cast<std::size_t>(idx)) - value) < 1e-9)
			continue;
		set_calib_param(candidate, static_cast<std::size_t>(idx), value);
		changed.push_back(static_cast<std::size_t>(idx));
	}
	if (changed.empty()) return result;
	std::lock_guard<std::mutex> motion_lock(motion_mutex_);
	if (motion_test_lease_.state() != MotionTestLease::State::READY ||
		motion_test_locked_.load(std::memory_order_acquire)) {
		result.successful = false;
		result.reason = "motion-test lease is active or locked; reset it before changing calibration geometry";
		return result;
	}
	std::string reason;
	if (!validate_calib(candidate, reason)) {
		result.successful = false;
		result.reason = reason;
		return result;
	}
	if (calib_sync_active_ || !calib_sync_done_atomic_.load(std::memory_order_relaxed)) {
		result.successful = false;
		result.reason = "calibration sync in progress; retry shortly";
		return result;
	}
	if (!calibration_active_.load(std::memory_order_acquire) && !idle_safe()) {
		result.successful = false;
		result.reason = "robot not idle-safe; stop the wheels or enter calibration mode first";
		return result;
	}
	if (calib_set_queue_.size() + changed.size() > 16) {
		result.successful = false;
		result.reason = "too many pending calibration parameter changes";
		return result;
	}
	for (const std::size_t idx : changed) {
		SetRequest req;
		req.index = idx;
		req.old_value = get_calib_param(calib_, idx);
		req.old_host_override = calib_host_override_[idx];
		calib_set_queue_.push_back(req);
		calib_host_override_[idx] = true;
	}
	calib_ = candidate;
	update_geometry_from_calib();
	pump_calib_queue();
	return result;
}

void CanGatewayNode::set_ros_param_internal(std::size_t index, double value)
{
	const auto &d = calib_param_defs()[index];
	const auto current = get_parameter(d.name);
	const bool same = d.is_double ?
		std::fabs(current.as_double() - value) < 1e-9 :
		current.as_int() == static_cast<int64_t>(std::llround(value));
	if (same) return;
	calib_internal_change_ = true;
	if (d.is_double) (void)set_parameter(rclcpp::Parameter(d.name, value));
	else (void)set_parameter(rclcpp::Parameter(d.name, static_cast<int64_t>(std::llround(value))));
	calib_internal_change_ = false;
}

void CanGatewayNode::mirror_mcu_value(std::size_t index, int32_t raw)
{
	const double value = calib_from_raw(index, raw);
	set_calib_param(calib_, index, value);
	update_geometry_from_calib();
	set_ros_param_internal(index, value);
}

void CanGatewayNode::rollback_user_set(std::size_t index, double old_value, bool old_host_override)
{
	set_calib_param(calib_, index, old_value);
	calib_host_override_[index] = old_host_override;
	update_geometry_from_calib();
	set_ros_param_internal(index, old_value);
}

uint8_t CanGatewayNode::next_calib_sequence()
{
	uint8_t seq = static_cast<uint8_t>(
		calib_sequence_.fetch_add(1, std::memory_order_relaxed) + 1u);
	if (seq == 0) {
		calib_sequence_.fetch_add(1, std::memory_order_relaxed);
		seq = 1;
	}
	return seq;
}

bool CanGatewayNode::send_calib_frame(uint8_t opcode, uint8_t param, int32_t value, uint8_t seq)
{
	protocol::CalibCommandFrame cmd{};
	cmd.opcode = opcode;
	cmd.param = param;
	cmd.value = value;
	cmd.sequence = seq;
	cmd.flags = protocol::CMD_FLAG_VALID;
	struct can_frame frame = {};
	frame.can_id = protocol::CAN_ID_CALIB_CMD;
	frame.can_dlc = protocol::encode_calib_command(frame.data, cmd);
	if (!can_iface_.write(&frame)) {
		RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
			"CAN write error (0x104): %s", can_iface_.get_last_error().c_str());
		return false;
	}
	return true;
}

bool CanGatewayNode::send_steer_frame(int16_t deg_x100, uint8_t seq)
{
	protocol::SteerTestCommand cmd{};
	cmd.steer_deg_x100 = deg_x100;
	cmd.sequence = seq;
	cmd.flags = protocol::CMD_FLAG_VALID;
	struct can_frame frame = {};
	frame.can_id = protocol::CAN_ID_STEER_TEST;
	frame.can_dlc = protocol::encode_steer_test(frame.data, cmd);
	if (!can_iface_.write(&frame)) {
		RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
			"CAN write error (0x105): %s", can_iface_.get_last_error().c_str());
		return false;
	}
	return true;
}

void CanGatewayNode::begin_sync()
{
	std::lock_guard<std::recursive_mutex> lock(calib_mutex_);
	if (calib_sync_active_) return;
	calib_sync_active_ = true;
	calib_sync_done_ = false;
	calib_sync_done_atomic_.store(false, std::memory_order_relaxed);
	calib_sync_index_ = 0;
	calib_sync_retries_ = 0;
	calib_sync_set_phase_ = false;
	calib_sync_set_list_.clear();
	calib_sync_set_pos_ = 0;
	send_sync_get(0);
}

void CanGatewayNode::send_sync_get(std::size_t index)
{
	const auto &d = calib_param_defs()[index];
	const uint8_t seq = next_calib_sequence();
	pending_ = PendingOp{};
	pending_.kind = PendingKind::SYNC_GET;
	pending_.seq = seq;
	pending_.opcode = protocol::CALIB_OP_GET;
	pending_.param = d.id;
	pending_.retries = calib_sync_retries_;
	pending_.deadline = rclcpp::Time(now().nanoseconds() + 300'000'000LL,
		get_clock()->get_clock_type());
	send_calib_frame(protocol::CALIB_OP_GET, d.id, 0, seq);
}

void CanGatewayNode::send_sync_set(std::size_t index)
{
	const auto &d = calib_param_defs()[index];
	const int32_t raw = calib_to_raw(index, get_calib_param(calib_, index));
	const uint8_t seq = next_calib_sequence();
	pending_ = PendingOp{};
	pending_.kind = PendingKind::SYNC_SET;
	pending_.seq = seq;
	pending_.opcode = protocol::CALIB_OP_SET;
	pending_.param = d.id;
	pending_.value = raw;
	pending_.retries = calib_sync_retries_;
	pending_.deadline = rclcpp::Time(now().nanoseconds() + 300'000'000LL,
		get_clock()->get_clock_type());
	send_calib_frame(protocol::CALIB_OP_SET, d.id, raw, seq);
}

void CanGatewayNode::finish_sync_gets()
{
	calib_sync_set_list_.clear();
	for (std::size_t i = 0; i < CALIB_PARAM_COUNT; ++i) {
		if (calib_host_override_[i]) calib_sync_set_list_.push_back(i);
	}
	calib_sync_set_phase_ = true;
	calib_sync_set_pos_ = 0;
	calib_sync_retries_ = 0;
	if (calib_sync_set_list_.empty()) {
		calib_sync_active_ = false;
		calib_sync_done_ = true;
		calib_sync_done_atomic_.store(true, std::memory_order_relaxed);
		RCLCPP_INFO(get_logger(), "Calibration sync complete (%zu MCU parameters)",
			CALIB_PARAM_COUNT);
		return;
	}
	send_sync_set(calib_sync_set_list_[0]);
}

void CanGatewayNode::maybe_start_sync()
{
	std::lock_guard<std::recursive_mutex> lock(calib_mutex_);
	if (resync_requested_.exchange(false, std::memory_order_acq_rel)) {
		if (pending_.kind == PendingKind::NONE && !calib_sync_active_) {
			if (clear_host_overrides_on_resync_.exchange(false, std::memory_order_acq_rel))
				calib_host_override_.fill(false);
			calib_sync_done_ = false;
			calib_sync_done_atomic_.store(false, std::memory_order_relaxed);
			begin_sync();
			return;
		}
		resync_requested_.store(true, std::memory_order_release);
		return;
	}
	if (calib_sync_done_ || calib_sync_active_ || pending_.kind != PendingKind::NONE ||
		pending_.done)
		return;
	const uint64_t status_ns = last_status_mono_ns_.load(std::memory_order_relaxed);
	if (status_ns == 0 || monotonic_now_ns() - status_ns > 3'000'000'000ULL) return;
	begin_sync();
}

void CanGatewayNode::pump_calib_queue()
{
	std::lock_guard<std::recursive_mutex> lock(calib_mutex_);
	if (calib_sync_active_ || pending_.kind != PendingKind::NONE || pending_.done ||
		calib_set_queue_.empty())
		return;
	const SetRequest &req = calib_set_queue_.front();
	const auto &d = calib_param_defs()[req.index];
	const int32_t raw = calib_to_raw(req.index, get_calib_param(calib_, req.index));
	const uint8_t seq = next_calib_sequence();
	pending_ = PendingOp{};
	pending_.kind = PendingKind::USER_SET;
	pending_.seq = seq;
	pending_.opcode = protocol::CALIB_OP_SET;
	pending_.param = d.id;
	pending_.value = raw;
	pending_.param_index = req.index;
	pending_.old_value = req.old_value;
	pending_.old_host_override = req.old_host_override;
	pending_.deadline = rclcpp::Time(now().nanoseconds() + 300'000'000LL,
		get_clock()->get_clock_type());
	send_calib_frame(protocol::CALIB_OP_SET, d.id, raw, seq);
}

void CanGatewayNode::handle_calib_reply(const protocol::CalibReply &reply)
{
	last_calib_result_.store(reply.result, std::memory_order_relaxed);
	last_calib_reply_ns_.store(monotonic_now_ns(), std::memory_order_relaxed);
	std::lock_guard<std::recursive_mutex> lock(calib_mutex_);
	if (pending_.kind == PendingKind::SERVICE) {
		if (reply.sequence == pending_.seq && reply.opcode == pending_.opcode) {
			pending_.done = true;
			pending_.result = reply.result;
			pending_.reply_value = reply.value;
			pending_.kind = PendingKind::NONE;
			calib_cv_.notify_all();
		}
		return;
	}
	if (pending_.kind == PendingKind::NONE || reply.sequence != pending_.seq) return;
	const PendingKind kind = pending_.kind;
	if (kind == PendingKind::SYNC_GET) {
		if (reply.opcode != protocol::CALIB_OP_GET) return;
		const std::size_t index = static_cast<std::size_t>(pending_.param - 1);
		if (reply.result == protocol::CALIB_RESULT_OK && index < CALIB_PARAM_COUNT) {
			if (!calib_host_override_[index]) mirror_mcu_value(index, reply.value);
		} else if (reply.result != protocol::CALIB_RESULT_OK) {
			RCLCPP_WARN(get_logger(), "Calibration GET param %u failed: result=%u",
				static_cast<unsigned>(pending_.param), static_cast<unsigned>(reply.result));
		}
		pending_ = PendingOp{};
		calib_sync_retries_ = 0;
		calib_sync_index_++;
		if (calib_sync_index_ < CALIB_PARAM_COUNT) send_sync_get(calib_sync_index_);
		else finish_sync_gets();
	} else if (kind == PendingKind::SYNC_SET) {
		if (reply.opcode != protocol::CALIB_OP_SET) return;
		if (reply.result != protocol::CALIB_RESULT_OK) {
			RCLCPP_ERROR(get_logger(), "Calibration SET param %u failed: result=%u",
				static_cast<unsigned>(pending_.param), static_cast<unsigned>(reply.result));
		}
		pending_ = PendingOp{};
		calib_sync_retries_ = 0;
		calib_sync_set_pos_++;
		if (calib_sync_set_pos_ < calib_sync_set_list_.size()) {
			send_sync_set(calib_sync_set_list_[calib_sync_set_pos_]);
		} else {
			calib_sync_active_ = false;
			calib_sync_done_ = true;
			calib_sync_done_atomic_.store(true, std::memory_order_relaxed);
			RCLCPP_INFO(get_logger(), "Calibration sync complete (%zu MCU parameters, %zu overrides applied)",
				CALIB_PARAM_COUNT, calib_sync_set_list_.size());
		}
	} else if (kind == PendingKind::USER_SET) {
		if (reply.opcode != protocol::CALIB_OP_SET) return;
		const std::size_t index = pending_.param_index;
		const double old_value = pending_.old_value;
		const bool old_host = pending_.old_host_override;
		if (reply.result != protocol::CALIB_RESULT_OK) {
			RCLCPP_WARN(get_logger(), "Calibration SET param %u rejected (result=%u); rolling back",
				static_cast<unsigned>(pending_.param), static_cast<unsigned>(reply.result));
			rollback_user_set(index, old_value, old_host);
		}
		pending_ = PendingOp{};
		if (!calib_set_queue_.empty()) calib_set_queue_.pop_front();
		pump_calib_queue();
	}
}

void CanGatewayNode::check_calib_timeouts()
{
	std::lock_guard<std::recursive_mutex> lock(calib_mutex_);
	if (pending_.kind == PendingKind::NONE || pending_.kind == PendingKind::SERVICE) return;
	if (now() < pending_.deadline) return;
	const PendingKind kind = pending_.kind;
	const int retries = pending_.retries;
	if (kind == PendingKind::SYNC_GET || kind == PendingKind::SYNC_SET) {
		if (retries < 3) {
			calib_sync_retries_ = retries + 1;
			if (kind == PendingKind::SYNC_GET) send_sync_get(calib_sync_index_);
			else send_sync_set(calib_sync_set_list_[calib_sync_set_pos_]);
			return;
		}
		RCLCPP_WARN(get_logger(), "Calibration %s param %u timed out",
			kind == PendingKind::SYNC_GET ? "GET" : "SET",
			static_cast<unsigned>(pending_.param));
		calib_sync_retries_ = 0;
		pending_ = PendingOp{};
		if (kind == PendingKind::SYNC_GET) {
			if (calib_sync_index_ == 0) {
				RCLCPP_ERROR(get_logger(),
					"MCU did not answer calibration GET; protocol v5 firmware is required");
				calib_sync_active_ = false;
				calib_sync_done_ = true;
				calib_sync_done_atomic_.store(true, std::memory_order_relaxed);
				return;
			}
			calib_sync_index_++;
			if (calib_sync_index_ < CALIB_PARAM_COUNT) send_sync_get(calib_sync_index_);
			else finish_sync_gets();
		} else {
			calib_sync_set_pos_++;
			if (calib_sync_set_pos_ < calib_sync_set_list_.size()) {
				send_sync_set(calib_sync_set_list_[calib_sync_set_pos_]);
			} else {
				calib_sync_active_ = false;
				calib_sync_done_ = true;
				calib_sync_done_atomic_.store(true, std::memory_order_relaxed);
			}
		}
	} else if (kind == PendingKind::USER_SET) {
		RCLCPP_WARN(get_logger(), "Calibration SET param %u timed out; rolling back",
			static_cast<unsigned>(pending_.param));
		const std::size_t index = pending_.param_index;
		const double old_value = pending_.old_value;
		const bool old_host = pending_.old_host_override;
		rollback_user_set(index, old_value, old_host);
		pending_ = PendingOp{};
		if (!calib_set_queue_.empty()) calib_set_queue_.pop_front();
		/* The MCU may have applied the SET and only the reply was lost; ask
		 * for a resync so the gateway reflects what the MCU actually holds. */
		resync_requested_.store(true, std::memory_order_release);
		pump_calib_queue();
	}
}

bool CanGatewayNode::send_service_request(uint8_t opcode, uint8_t param, int32_t value,
	bool use_steer, int16_t steer_deg_x100, std::chrono::milliseconds timeout,
	uint8_t &result, int32_t &reply_value)
{
	const uint8_t seq = next_calib_sequence();
	{
		std::lock_guard<std::recursive_mutex> lock(calib_mutex_);
		if (pending_.kind != PendingKind::NONE || pending_.done) return false;
		pending_ = PendingOp{};
		pending_.kind = PendingKind::SERVICE;
		pending_.seq = seq;
		pending_.opcode = use_steer ? protocol::CALIB_OP_STEER_TEST : opcode;
		pending_.param = param;
		pending_.value = value;
		pending_.use_steer = use_steer;
		pending_.deadline = rclcpp::Time(now().nanoseconds() +
			static_cast<int64_t>(timeout.count()) * 1'000'000LL,
			get_clock()->get_clock_type());
	}
	/* can0's TX queue is shallow (qlen=10) and can transiently return
	 * ENOBUFS while the MCP2515 drains; retry the initial request instead of
	 * waiting 300 ms for a reply to a frame that was never queued. */
	bool sent = false;
	for (int attempt = 0; attempt < 200 && !sent; ++attempt) {
		sent = use_steer ? send_steer_frame(steer_deg_x100, seq)
				 : send_calib_frame(opcode, param, value, seq);
		if (!sent) std::this_thread::sleep_for(std::chrono::milliseconds(1));
	}
	if (!sent) {
		std::lock_guard<std::recursive_mutex> lock(calib_mutex_);
		if (pending_.kind == PendingKind::SERVICE && pending_.seq == seq)
			pending_ = PendingOp{};
		return false;
	}
	std::unique_lock<std::recursive_mutex> lock(calib_mutex_);
	const bool done = calib_cv_.wait_for(lock, timeout, [&] {
		return pending_.kind == PendingKind::NONE && pending_.done && pending_.seq == seq;
	});
	if (!done) {
		if (pending_.kind == PendingKind::SERVICE && pending_.seq == seq)
			pending_ = PendingOp{};
		return false;
	}
	result = pending_.result;
	reply_value = pending_.reply_value;
	/* Release the completed service slot before returning so the executor
	 * thread can start a requested resync without racing this waiter. */
	pending_ = PendingOp{};
	return true;
}

void CanGatewayNode::handle_motion_test_lease(
	const std::shared_ptr<robot_can_gateway::srv::MotionTestLease::Request> request,
	std::shared_ptr<robot_can_gateway::srv::MotionTestLease::Response> response)
{
	std::unique_lock<std::mutex> call_lock(service_call_mutex_, std::try_to_lock);
	if (!call_lock.owns_lock()) {
		response->ok = false;
		response->message = "another calibration or motion-test service call is in progress";
		return;
	}
	std::lock_guard<std::mutex> service_lock(motion_service_mutex_);
	const uint64_t now_ns = monotonic_now_ns();
	const auto clear_motion = [&] {
		motion_test_locked_.store(true, std::memory_order_release);
		motion_test_source_epoch_ns_.store(now_ns, std::memory_order_release);
		motion_test_source_epoch_system_ns_.store(system_now_ns(), std::memory_order_release);
		cached_vx_.store(0.0, std::memory_order_relaxed);
		cached_wz_.store(0.0, std::memory_order_relaxed);
		last_cmd_vel_ns_.store(0, std::memory_order_relaxed);
	};
	const std::string &action = request->action;
	if (action == "acquire") {
		const double duration_sec = request->requested_duration_sec;
		if (!std::isfinite(duration_sec) || duration_sec < 0.0 ||
			duration_sec > static_cast<double>(MotionTestLease::MAX_DURATION_NS) / 1e9) {
			response->ok = false;
			response->message = "requested duration must be between 0 and 2 seconds";
			return;
		}
		const uint64_t duration_ns = duration_sec == 0.0 ? MotionTestLease::MAX_DURATION_NS :
			static_cast<uint64_t>(duration_sec * 1e9);
		std::lock_guard<std::mutex> lock(motion_mutex_);
		const std::string precheck = motion_test_precheck();
		if (!precheck.empty()) {
			response->ok = false;
			response->message = precheck;
			return;
		}
		const double wheelbase = wheelbase_m_.load(std::memory_order_acquire);
		const double steer_min = steer_min_deg_.load(std::memory_order_acquire) * DEG_TO_RAD;
		const double steer_max = steer_max_deg_.load(std::memory_order_acquire) * DEG_TO_RAD;
		uint64_t token = 0;
		if (motion_test_locked_.load(std::memory_order_acquire) ||
			!motion_test_lease_.acquire(now_ns, duration_ns, request->vx, request->wz,
				wheelbase, steer_min, steer_max, token)) {
			response->ok = false;
			response->message = "lease is locked or command violates duration/speed/Ackermann limits";
			return;
		}
		motion_test_source_epoch_ns_.store(now_ns, std::memory_order_release);
		motion_test_source_epoch_system_ns_.store(system_now_ns(), std::memory_order_release);
		cached_vx_.store(0.0, std::memory_order_relaxed);
		cached_wz_.store(0.0, std::memory_order_relaxed);
		last_cmd_vel_ns_.store(0, std::memory_order_relaxed);
		response->ok = true;
		response->token = token;
		response->message = "best-effort motion test active; ROS process timing is not a hard safety cutoff";
		return;
	}
	if (action == "command") {
		std::lock_guard<std::mutex> lock(motion_mutex_);
		const double wheelbase = wheelbase_m_.load(std::memory_order_acquire);
		const double steer_min = steer_min_deg_.load(std::memory_order_acquire) * DEG_TO_RAD;
		const double steer_max = steer_max_deg_.load(std::memory_order_acquire) * DEG_TO_RAD;
		const bool safety_ok = can_ready() && !calibration_active_.load(std::memory_order_acquire) &&
			calib_sync_done_atomic_.load(std::memory_order_acquire) &&
			!estop_active_.load(std::memory_order_acquire) &&
			!mcu_estop_active_.load(std::memory_order_acquire) &&
			!estop_release_pending_.load(std::memory_order_acquire) &&
			!can_rx_fault_.load(std::memory_order_acquire) &&
			!(last_status_flags_.load(std::memory_order_acquire) & protocol::SYS_FLAG_FAULT) &&
			last_status_mono_ns_.load(std::memory_order_acquire) != 0 &&
			now_ns >= last_status_mono_ns_.load(std::memory_order_acquire) &&
			now_ns - last_status_mono_ns_.load(std::memory_order_acquire) <= 3'000'000'000ULL &&
			last_speed_mono_ns_.load(std::memory_order_acquire) != 0 &&
			now_ns >= last_speed_mono_ns_.load(std::memory_order_acquire) &&
			now_ns - last_speed_mono_ns_.load(std::memory_order_acquire) <= 500'000'000ULL;
		if (!safety_ok) {
			motion_test_lease_.lock(now_ns);
			clear_motion();
			response->ok = false;
			response->message = "motion-test safety precondition failed; lease locked";
			return;
		}
		if (motion_test_lease_.command(now_ns, request->token, request->vx, request->wz,
			wheelbase, steer_min, steer_max)) {
			response->ok = true;
			response->token = request->token;
			response->message = "motion-test heartbeat and target accepted";
			return;
		}
		if (motion_test_lease_.state() == MotionTestLease::State::LOCKED) clear_motion();
		response->ok = false;
		response->message = "invalid token, expired lease, or command outside motion-test limits";
		return;
	}
	if (action == "release") {
		std::lock_guard<std::mutex> lock(motion_mutex_);
		if (!motion_test_lease_.release(now_ns, request->token)) {
			response->ok = false;
			response->message = "invalid token or no active motion-test lease";
			return;
		}
		clear_motion();
		response->ok = true;
		response->message = "motion-test stopped; lockout requires a safe reset";
		return;
	}
	if (action == "reset") {
		std::lock_guard<std::mutex> lock(motion_mutex_);
		const std::string precheck = motion_test_precheck();
		if (!precheck.empty()) {
			response->ok = false;
			response->message = precheck;
			return;
		}
		const uint64_t last_source_ns = last_motion_source_ns_.load(std::memory_order_acquire);
		if (!motion_test_lease_.reset(now_ns, last_source_ns, true)) {
			response->ok = false;
			response->message = "motion-test lockout has not been quiet for one second";
			return;
		}
		motion_test_locked_.store(false, std::memory_order_release);
		motion_test_source_epoch_ns_.store(now_ns, std::memory_order_release);
		motion_test_source_epoch_system_ns_.store(system_now_ns(), std::memory_order_release);
		cached_vx_.store(0.0, std::memory_order_relaxed);
		cached_wz_.store(0.0, std::memory_order_relaxed);
		last_cmd_vel_ns_.store(0, std::memory_order_relaxed);
		response->ok = true;
		response->message = "motion-test lockout reset; ordinary /cmd_vel may be accepted after the settle window";
		return;
	}
	response->ok = false;
	response->message = "unknown motion-test action; use acquire, command, release, or reset";
}

void CanGatewayNode::handle_calib_service(
	const std::shared_ptr<robot_can_gateway::srv::CalibCommand::Request> request,
	std::shared_ptr<robot_can_gateway::srv::CalibCommand::Response> response)
{
	std::unique_lock<std::mutex> call_lock(service_call_mutex_, std::try_to_lock);
	if (!call_lock.owns_lock()) {
		response->ok = false;
		response->message = "another calibration service call is in progress";
		return;
	}
	const std::string &cmd = request->command;
	uint8_t result = 0xFF;
	int32_t reply_value = 0;

	if (cmd == "status") {
		std::ostringstream oss;
		oss << "session_active=" << (calibration_active_.load() ? "true" : "false")
		    << " synced=" << (calib_sync_done_atomic_.load() ? "true" : "false")
		    << " last_result=" << static_cast<unsigned>(last_calib_result_.load())
		    << " steer_center_us=" << steer_center_us_.load(std::memory_order_relaxed)
		    << " steer_min_deg=" << steer_min_deg_.load(std::memory_order_relaxed)
		    << " steer_max_deg=" << steer_max_deg_.load(std::memory_order_relaxed)
		    << " wheelbase_mm=" << wheelbase_m_.load(std::memory_order_relaxed) * 1000.0
		    << " track_width_mm=" << track_width_m_.load(std::memory_order_relaxed) * 1000.0;
		response->ok = true;
		response->message = oss.str();
		return;
	}
	if (cmd == "enter") {
		std::lock_guard<std::recursive_mutex> lock(calib_mutex_);
		std::lock_guard<std::mutex> motion_lock(motion_mutex_);
		if (motion_test_lease_.state() == MotionTestLease::State::ACTIVE) {
			response->ok = false;
			response->message = "motion-test lease is active; release or wait for its timeout before calibration";
			return;
		}
		if (calibration_active_.load()) {
			response->ok = true;
			response->message = "calibration session already active";
			return;
		}
		if (pending_.kind != PendingKind::NONE || pending_.done || calib_sync_active_ ||
			!calib_sync_done_atomic_.load()) {
			response->ok = false;
			response->message = "calibration sync in progress; retry shortly";
			return;
		}
		if (!idle_safe() || motion_test_locked_.load(std::memory_order_acquire)) {
			response->ok = false;
			response->message = "robot not idle-safe or motion-test lockout is active; stop and reset before calibration";
			return;
		}
		calibration_active_.store(true, std::memory_order_release);
		session_ending_.store(false, std::memory_order_release);
		cached_vx_.store(0.0, std::memory_order_relaxed);
		cached_wz_.store(0.0, std::memory_order_relaxed);
		last_cmd_vel_ns_.store(0, std::memory_order_relaxed);
		gimbal_pan_deg_x100_.store(0, std::memory_order_relaxed);
		gimbal_tilt_deg_x100_.store(0, std::memory_order_relaxed);
		gimbal_enabled_.store(true, std::memory_order_relaxed);
		const uint64_t now_ns = monotonic_now_ns();
		const uint8_t seq = next_calib_sequence();
		if (send_calib_frame(protocol::CALIB_OP_SESSION, 0, 0, seq))
			last_session_keepalive_ns_.store(now_ns, std::memory_order_relaxed);
		response->ok = true;
		response->message = "calibration session started; wheels locked and steering/gimbal centered";
		return;
	}
	if (cmd == "exit") {
		{
			std::lock_guard<std::recursive_mutex> lock(calib_mutex_);
			if (!calibration_active_.load()) {
				response->ok = false;
				response->message = "calibration session is not active";
				return;
			}
			if (pending_.kind != PendingKind::NONE || pending_.done) {
				response->ok = false;
				response->message = "gateway busy with another calibration request";
				return;
			}
			session_ending_.store(true, std::memory_order_release);
		}
		bool got = false;
		for (int attempt = 0; attempt < 2 && !got; ++attempt) {
			got = send_service_request(protocol::CALIB_OP_END, 0, 0, false, 0,
				std::chrono::milliseconds(500), result, reply_value);
		}
		calibration_active_.store(false, std::memory_order_release);
		session_ending_.store(false, std::memory_order_release);
		if (!got) {
			response->ok = false;
			response->message = "END timeout; MCU will close the session after its 800 ms watchdog";
			return;
		}
		response->ok = (result == protocol::CALIB_RESULT_OK);
		response->message = response->ok ?
			"calibration session ended; steering/gimbal centered, wheels braked" :
			("END rejected: result=" + std::to_string(result));
		return;
	}
	if (cmd == "servo_pulse") {
		if (!calibration_active_.load()) {
			response->ok = false;
			response->message = "servo_pulse requires an active calibration session";
			return;
		}
		{
			std::lock_guard<std::recursive_mutex> lock(calib_mutex_);
			if (pending_.kind != PendingKind::NONE || pending_.done) {
				response->ok = false;
				response->message = "gateway busy with another calibration request";
				return;
			}
		}

		if (request->axis < 1 || request->axis > 3) {
			response->ok = false;
			response->message = "axis must be 1=tilt, 2=pan, 3=steer";
			return;
		}
		if (!std::isfinite(request->value)) {
			response->ok = false;
			response->message = "pulse value must be finite";
			return;
		}
		const long pulse = std::lround(request->value);
		if (pulse < 500 || pulse > 2500) {
			response->ok = false;
			response->message = "pulse must be 500..2500 us";
			return;
		}
		bool got = false;
		for (int attempt = 0; attempt < 2 && !got; ++attempt) {
			got = send_service_request(protocol::CALIB_OP_RAW_SERVO,
				static_cast<uint8_t>(request->axis), static_cast<int32_t>(pulse), false, 0,
				std::chrono::milliseconds(300), result, reply_value);
		}
		if (!got) {
			response->ok = false;
			response->message = "MCU did not answer RAW_SERVO";
			return;
		}
		if (result != protocol::CALIB_RESULT_OK) {
			response->ok = false;
			response->message = "RAW_SERVO rejected: result=" + std::to_string(result);
			return;
		}
		response->ok = true;
		response->message = "axis " + std::to_string(request->axis) +
			" raw pulse " + std::to_string(reply_value) + " us";
		return;
	}
	if (cmd == "steer_deg") {
		if (!calibration_active_.load()) {
			response->ok = false;
			response->message = "steer_deg requires an active calibration session";
			return;
		}
		{
			std::lock_guard<std::recursive_mutex> lock(calib_mutex_);
			if (pending_.kind != PendingKind::NONE || pending_.done) {
				response->ok = false;
				response->message = "gateway busy with another calibration request";
				return;
			}
		}

		if (!std::isfinite(request->value)) {
			response->ok = false;
			response->message = "steer angle must be finite";
			return;
		}
		const double lo = steer_min_deg_.load(std::memory_order_relaxed);
		const double hi = steer_max_deg_.load(std::memory_order_relaxed);
		if (request->value < lo || request->value > hi) {
			response->ok = false;
			response->message = "steer angle outside calibrated limits [" +
				std::to_string(lo) + ", " + std::to_string(hi) + "]";
			return;
		}
		const long deg_x100 = std::lround(request->value * 100.0);
		if (deg_x100 < -9000 || deg_x100 > 9000) {
			response->ok = false;
			response->message = "steer angle out of int16 centi-degree range";
			return;
		}
		bool got = false;
		for (int attempt = 0; attempt < 2 && !got; ++attempt) {
			got = send_service_request(protocol::CALIB_OP_STEER_TEST, 0, 0, true,
				static_cast<int16_t>(deg_x100), std::chrono::milliseconds(300), result, reply_value);
		}
		if (!got) {
			response->ok = false;
			response->message = "MCU did not answer STEER_TEST";
			return;
		}
		if (result != protocol::CALIB_RESULT_OK) {
			response->ok = false;
			response->message = "STEER_TEST rejected: result=" + std::to_string(result);
			return;
		}
		response->ok = true;
		response->message = "steer " + std::to_string(request->value) +
			" deg -> pulse " + std::to_string(reply_value) + " us";
		return;
	}
	if (cmd == "save" || cmd == "defaults") {
		if (!calibration_active_.load() && !idle_safe()) {
			response->ok = false;
			response->message = "robot not idle-safe; stop the wheels or enter calibration mode first";
			return;
		}
		{
			std::lock_guard<std::recursive_mutex> lock(calib_mutex_);
			if (pending_.kind != PendingKind::NONE || pending_.done) {
				response->ok = false;
				response->message = "gateway busy with another calibration request";
				return;
			}
		}

		const bool is_save = (cmd == "save");
		bool got = false;
		const int attempts = is_save ? 1 : 2;
		for (int attempt = 0; attempt < attempts && !got; ++attempt) {
			got = send_service_request(
				is_save ? protocol::CALIB_OP_SAVE : protocol::CALIB_OP_DEFAULTS, 0, 0, false, 0,
				std::chrono::milliseconds(3000), result, reply_value);
		}
		if (!got) {
			if (!is_save) resync_requested_.store(true, std::memory_order_release);
			response->ok = false;
			response->message = std::string(is_save ? "SAVE" : "DEFAULTS") + " timeout (3 s)";
			return;
		}
		if (result != protocol::CALIB_RESULT_OK) {
			response->ok = false;
			response->message = std::string(is_save ? "SAVE" : "DEFAULTS") +
				" failed: result=" + std::to_string(result) +
				" diag=" + std::to_string(reply_value);
			return;
		}
		if (!is_save) {
			/* Explicit DEFAULTS discards launch/user overrides: the next
			 * resync mirrors the MCU defaults back into the ROS parameters. */
			calib_sync_done_atomic_.store(false, std::memory_order_release);
			clear_host_overrides_on_resync_.store(true, std::memory_order_release);
			resync_requested_.store(true, std::memory_order_release);
		}
		response->ok = true;
		response->message = is_save ? "calibration saved to MCU flash" :
			"defaults restored; resyncing parameters from MCU";
		return;
	}
	response->ok = false;
	response->message = "unknown command; use enter|exit|servo_pulse|steer_deg|save|defaults|status";
}

} // namespace robot_can_gateway

int main(int argc, char **argv)
{
	rclcpp::init(argc, argv);
	std::shared_ptr<robot_can_gateway::CanGatewayNode> node;
	try {
		node = std::make_shared<robot_can_gateway::CanGatewayNode>();
	} catch (const std::exception &e) {
		RCLCPP_FATAL(rclcpp::get_logger("can_gateway"), "Startup failed: %s", e.what());
		rclcpp::shutdown();
		return 1;
	}
	if (!node->start()) {
		RCLCPP_FATAL(node->get_logger(), "CAN interface unavailable; gateway not started");
		rclcpp::shutdown();
		return 1;
	}
	if (robot_can_gateway::set_realtime_priority(75) != 0) {
		RCLCPP_WARN(node->get_logger(), "Failed to set SCHED_FIFO 75 for executor: %s",
			strerror(errno));
	}
	rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 2);
	executor.add_node(node);
	executor.spin();
	rclcpp::shutdown();
	return 0;
}
