#pragma once

#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <rcl_interfaces/msg/set_parameters_result.hpp>
#include <rclcpp/parameter.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/battery_state.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/vector3.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float32.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <diagnostic_msgs/msg/diagnostic_status.hpp>

#include "robot_can_gateway/can_interface.hpp"
#include "robot_can_gateway/can_protocol.hpp"
#include "robot_can_gateway/kinematics.hpp"
#include "robot_can_gateway/ring_buffer.hpp"
#include "robot_can_gateway/srv/calib_command.hpp"
#include "robot_can_gateway/srv/motion_test_lease.hpp"
#include "robot_can_gateway/motion_test_lease.hpp"

namespace robot_can_gateway
{

// Runtime calibration mirrored from the MCU (or supplied by host parameters).
// Index 0 is the unused SERVO1, 1=tilt, 2=pan, 3=steer.
struct CalibValues
{
	double center_us[4]{1500, 1455, 1400, 1435};
	double min_us[4]{500, 940, 700, 660};
	double max_us[4]{2500, 1970, 2100, 2210};
	double us_per_deg[4]{0.0, 20.6, 17.5, 31.0};
	double min_deg[4]{0.0, -25.0, -40.0, -25.0};
	double max_deg[4]{0.0, 25.0, 40.0, 25.0};
	double wheel_diameter_mm{65.0};
	double gear_ratio{30.0};
	double encoder_lines{13.0};
	double wheelbase_mm{218.0};
	double track_width_mm{195.0};
};

struct CalibParamDef
{
	const char *name;
	uint8_t id;
	bool is_double;
};

class CanGatewayNode : public rclcpp::Node
{
public:
	explicit CanGatewayNode(const std::string &can_iface = "can0");
	~CanGatewayNode();

	bool start();

private:
	void can_read_loop();
	void process_telemetry();

	void publish_odom_raw(const nav_msgs::msg::Odometry &msg);
	void publish_imu(const sensor_msgs::msg::Imu &msg);

	void cmd_vel_callback(const geometry_msgs::msg::Twist::SharedPtr msg,
		const rclcpp::MessageInfo &info);
	void estop_callback(const std_msgs::msg::Bool::SharedPtr msg,
		const rclcpp::MessageInfo &info);
	void gimbal_callback(const geometry_msgs::msg::Vector3::SharedPtr msg);
	// /steer_cmd (degrees): steering angle while E-stop is active. E-stop
	// latches propulsion only, so steering and the gimbal stay controllable.
	void steer_callback(const std_msgs::msg::Float32::SharedPtr msg);

	// 100 Hz: transmit command watchdog, E-stop keepalive, and 20 Hz gimbal target.
	void can_tx_timer_callback();
	void publish_joint_states();
	void publish_diagnostics();

	bool accept_sequence(std::size_t index, uint8_t sequence, uint64_t received_ns);
	bool valid_command_input(double value, double limit) const;
	bool send_estop(uint8_t state);
	void request_estop_release();
	// Enter a new stop/fault epoch: latch motion off, revoke every earlier
	// release authorization, and remember when it happened on the system clock
	// so a queued /emergency_stop message cannot re-authorize motion.
	void latch_stop_epoch(int64_t system_ns);
	bool send_gimbal_target();
	bool send_steer_target();
	bool can_ready() const;

	// ---- Runtime calibration (protocol v5) ----
	static constexpr std::size_t CALIB_PARAM_COUNT = 23;
	enum class PendingKind { NONE, SYNC_GET, SYNC_SET, USER_SET, SERVICE };
	struct PendingOp
	{
		PendingKind kind{PendingKind::NONE};
		uint8_t seq{0};
		uint8_t opcode{0};
		uint8_t param{0};
		int32_t value{0};
		bool use_steer{false};
		int retries{0};
		rclcpp::Time deadline{0, 0, RCL_ROS_TIME};
		std::size_t param_index{0};
		double old_value{0.0};
		bool old_host_override{false};
		bool done{false};
		uint8_t result{0};
		int32_t reply_value{0};
	};
	struct SetRequest
	{
		std::size_t index{0};
		double old_value{0.0};
		bool old_host_override{false};
	};

	void declare_calibration_parameters();
	rcl_interfaces::msg::SetParametersResult on_set_parameters(
		const std::vector<rclcpp::Parameter> &params);
	void handle_calib_reply(const protocol::CalibReply &reply);
	void check_calib_timeouts();
	void maybe_start_sync();
	void begin_sync();
	void send_sync_get(std::size_t index);
	void send_sync_set(std::size_t index);
	void finish_sync_gets();
	void pump_calib_queue();
	void rollback_user_set(std::size_t index, double old_value, bool old_host_override);
	void mirror_mcu_value(std::size_t index, int32_t raw);
	void set_ros_param_internal(std::size_t index, double value);
	void update_geometry_from_calib();
	bool validate_calib(const CalibValues &v, std::string &reason) const;
	bool idle_safe() const;
	std::string motion_test_precheck() const;
	void handle_calib_service(
		const std::shared_ptr<robot_can_gateway::srv::CalibCommand::Request> request,
		std::shared_ptr<robot_can_gateway::srv::CalibCommand::Response> response);
	void handle_motion_test_lease(
		const std::shared_ptr<robot_can_gateway::srv::MotionTestLease::Request> request,
		std::shared_ptr<robot_can_gateway::srv::MotionTestLease::Response> response);
	bool send_service_request(uint8_t opcode, uint8_t param, int32_t value,
		bool use_steer, int16_t steer_deg_x100, std::chrono::milliseconds timeout,
		uint8_t &result, int32_t &reply_value);
	uint8_t next_calib_sequence();
	bool send_calib_frame(uint8_t opcode, uint8_t param, int32_t value, uint8_t seq);
	bool send_steer_frame(int16_t deg_x100, uint8_t seq);
	int calib_param_index(const std::string &name) const;
	double get_calib_param(const CalibValues &v, std::size_t index) const;
	void set_calib_param(CalibValues &v, std::size_t index, double value) const;
	int32_t calib_to_raw(std::size_t index, double value) const;
	double calib_from_raw(std::size_t index, int32_t raw) const;

	CanInterface can_iface_;
	CanRingBuffer ringbuf_;

	// Publishers
	rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_raw_pub_;
	rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
	rclcpp::Publisher<sensor_msgs::msg::BatteryState>::SharedPtr battery_pub_;
	rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_state_pub_;
	rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diag_pub_;

	// Subscriptions
	rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
	rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr estop_sub_;
	rclcpp::Subscription<geometry_msgs::msg::Vector3>::SharedPtr gimbal_sub_;
	rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr steer_sub_;

	// Timers
	rclcpp::TimerBase::SharedPtr process_timer_; // 250 Hz drain/decode timer
	rclcpp::TimerBase::SharedPtr can_tx_timer_; // 100 Hz command/E-stop timer
	rclcpp::TimerBase::SharedPtr joint_state_timer_; // 50 Hz steering/gimbal TF state
	rclcpp::TimerBase::SharedPtr stats_timer_; // 1 Hz diagnostics

	// Calibration service runs on its own callback group so it can wait for a
	// CAN reply while the 100 Hz timers keep running on the executor.
	rclcpp::CallbackGroup::SharedPtr calib_service_group_;
	rclcpp::Service<robot_can_gateway::srv::CalibCommand>::SharedPtr calib_srv_;
	rclcpp::Service<robot_can_gateway::srv::MotionTestLease>::SharedPtr motion_test_lease_srv_;
	rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_handle_;

	// Cached /cmd_vel; encoded directly as v [mm/s] and omega [mrad/s].
	std::atomic<double> cached_vx_;
	std::atomic<double> cached_wz_;
	std::atomic<int64_t> last_cmd_vel_ns_;
	std::atomic<bool> estop_active_; // /emergency_stop request
	std::atomic<bool> estop_release_authorized_; // explicit false input since last engage
	std::atomic<bool> mcu_estop_active_; // latest MCU 0x205 status flag
	std::atomic<bool> estop_release_pending_; // retry release until MCU status clears
	std::atomic<uint64_t> last_estop_release_attempt_ns_;
	std::atomic<uint64_t> last_estop_release_sent_monotonic_ns_;
	std::atomic<uint64_t> estop_release_failures_;
	std::atomic<uint8_t> motor_sequence_;
	std::atomic<uint8_t> estop_sequence_; // fixed engage request until next engage event
	// Explicit release transaction. A MCU that reports BOOT has not armed this
	// session yet and refuses every release, so the gateway must send an ENGAGE
	// and wait for the ENGAGED status that fixes the transaction base.
	uint8_t release_sequence_{0};
	uint8_t release_base_token_{0};
	uint8_t release_base_state_{0};
	uint8_t release_base_fault_{0};
	bool release_sequence_valid_{false};
	uint8_t last_estop_token_{0};
	uint8_t last_estop_state_{0};
	uint64_t last_status_monotonic_ns_{0};
	std::atomic<bool> can_rx_fault_{false};
	int64_t command_accept_after_system_ns_{0};
	// System-clock instant of the newest stop/fault epoch. A /emergency_stop
	// "release" that was received before this instant is a stale queued message
	// and must never re-authorize motion (reliable QoS keeps such messages).
	std::atomic<int64_t> estop_stop_epoch_system_ns_;
	// Same instant on the monotonic clock, used when the RMW does not expose a
	// receive timestamp: a queued message is then only rejected by requiring a
	// quiet settle window after the stop instead of exact ordering.
	std::atomic<uint64_t> estop_stop_epoch_monotonic_ns_;
	// Set once an incoming message carries a non-zero RMW receive timestamp.
	// Informational only: without the field the gateway degrades to the settle
	// window (see estop_callback) instead of refusing every command forever.
	std::atomic<bool> rx_timestamp_supported_;

	// Cached safe gimbal target. No command timeout resets this target.
	std::atomic<int16_t> gimbal_pan_deg_x100_;
	std::atomic<int16_t> gimbal_tilt_deg_x100_;
	std::atomic<bool> gimbal_enabled_;
	std::atomic<uint8_t> gimbal_sequence_;
	uint8_t tx_tick_;
	// Cached E-stop steering target (degrees x100). Only transmitted while
	// E-stop is engaged; a command received outside E-stop is rejected.
	std::atomic<int16_t> steer_deg_x100_;
	std::atomic<uint8_t> steer_sequence_;
	std::atomic<bool> steer_cmd_seen_;

	// Odometry integration (executor thread only)
	OdometryPose odom_pose_;
	bool have_accel_;
	uint64_t last_accel_received_monotonic_ns_;
	uint64_t previous_speed_monotonic_ns_;
	double cached_accel_x_;
	double cached_accel_y_;
	double cached_accel_z_;
	double cached_imu_temperature_c_;

	// Per-ID sequence freshness (executor thread only): speed, PWM, accel, status.
	std::array<uint8_t, 4> last_sequence_;
	std::array<bool, 4> sequence_seen_;
	std::array<uint64_t, 4> sequence_received_ns_{};

	// Frame counters + per-second rate tracking:
	// speed, PWM, accel, gyro/temp, status, invalid, drops, total.
	std::atomic<uint64_t> frame_counts_[8];
	uint64_t prev_counts_[8];
	std::atomic<int64_t> last_status_ns_;
	std::atomic<int64_t> last_can_rx_ns_;
	std::atomic<uint8_t> last_status_flags_;
	std::atomic<uint8_t> last_fault_code_;
	std::atomic<uint16_t> last_battery_mv_;
	std::atomic<bool> last_battery_valid_;
	std::atomic<bool> last_gimbal_enabled_;

	// ---- Calibration state ----
	CalibValues calib_;
	std::array<bool, CALIB_PARAM_COUNT> calib_host_override_{};
	bool calib_internal_change_{false};
	bool calib_sync_active_{false};
	bool calib_sync_done_{false};
	std::size_t calib_sync_index_{0};
	int calib_sync_retries_{0};
	bool calib_sync_set_phase_{false};
	std::vector<std::size_t> calib_sync_set_list_;
	std::size_t calib_sync_set_pos_{0};
	std::deque<SetRequest> calib_set_queue_;
	std::atomic<uint8_t> calib_sequence_{0};
	std::atomic<bool> calibration_active_{false};
	std::atomic<bool> session_ending_{false};
	std::atomic<uint64_t> last_session_keepalive_ns_{0};
	std::atomic<bool> resync_requested_{false};
	std::atomic<bool> calib_sync_done_atomic_{false};
	std::atomic<uint8_t> last_calib_result_{0};
	std::atomic<uint64_t> last_calib_reply_ns_{0};
	mutable std::recursive_mutex calib_mutex_;
	PendingOp pending_;
	std::condition_variable_any calib_cv_;
	std::mutex service_call_mutex_;
	std::mutex motion_mutex_;
	std::mutex motion_service_mutex_;
	MotionTestLease motion_test_lease_{1};
	std::atomic<bool> motion_test_locked_{false};
	std::atomic<uint64_t> last_motion_source_ns_{0};
	std::atomic<uint64_t> motion_test_source_epoch_ns_{0};
	std::atomic<int64_t> motion_test_source_epoch_system_ns_{0};
	// Atomics used by the service thread for safety checks and limits.
	std::atomic<uint64_t> last_status_mono_ns_{0};
	std::atomic<uint64_t> last_speed_mono_ns_{0};
	std::atomic<int16_t> last_left_mm_s_{0};
	std::atomic<int16_t> last_right_mm_s_{0};
	std::atomic<double> track_width_m_{0.195};
	std::atomic<double> wheelbase_m_{0.218};
	std::atomic<double> steer_min_deg_{-25.0};
	std::atomic<double> steer_max_deg_{25.0};
	std::atomic<int> steer_center_us_{1435};
	std::atomic<bool> clear_host_overrides_on_resync_{false};
	std::atomic<double> pan_min_deg_{-40.0};
	std::atomic<double> pan_max_deg_{40.0};
	std::atomic<double> tilt_min_deg_{-25.0};
	std::atomic<double> tilt_max_deg_{25.0};

	std::atomic<bool> running_;
	std::thread can_thread_;
};

} // namespace robot_can_gateway
