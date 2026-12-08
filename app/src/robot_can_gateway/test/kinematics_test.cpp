#include "robot_can_gateway/kinematics.hpp"

#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <string>

namespace
{

void expect(bool condition, const std::string &message)
{
	if (!condition) {
		std::cerr << "FAIL: " << message << '\n';
		std::exit(1);
	}
}

bool near(double actual, double expected, double tolerance = 1e-9)
{
	return std::fabs(actual - expected) <= tolerance;
}

} // namespace

int main()
{
	using namespace robot_can_gateway;

	const auto spin = inverse_kinematics_ackermann(0.0, 1.0);
	expect(!spin.valid && spin.left_speed == 0 && spin.right_speed == 0,
		"pure rotation must be rejected with zero wheel speeds");

	const auto straight = inverse_kinematics_ackermann(0.5, 0.0);
	expect(straight.valid && !straight.saturated && straight.steering_angle == 0.0,
		"unsaturated straight steering");
	expect(near(straight.left_speed, 502) && near(straight.right_speed, 497),
		"straight calibration gains");
	const WheelSpeeds straight_feedback = {straight.left_speed, 0, 0, straight.right_speed};
	expect(near(forward_kinematics(straight_feedback).v_x, 0.5, 0.002),
		"forward/inverse compensation consistency");

	const auto left = inverse_kinematics_ackermann(0.5, 1.0);
	expect(left.valid && !left.saturated && left.steering_angle > 0.0,
		"ordinary left turn is not saturated");
	expect(left.left_speed < left.right_speed, "left turn inner/outer rear speeds");
	const auto right = inverse_kinematics_ackermann(0.5, -1.0);
	expect(right.valid && right.steering_angle < 0.0, "right turn steering");
	expect(right.left_speed > right.right_speed, "right turn inner/outer rear speeds");

	const double nan = std::numeric_limits<double>::quiet_NaN();
	const double inf = std::numeric_limits<double>::infinity();
	for (const auto &command : {
		inverse_kinematics_ackermann(nan, 0.0),
		inverse_kinematics_ackermann(0.0, nan),
		inverse_kinematics_ackermann(inf, 0.0),
		inverse_kinematics_ackermann(0.0, -inf)}) {
		expect(!command.valid && command.left_speed == 0 && command.right_speed == 0,
			"NaN/Inf must be finite-safe and rejected");
	}
	const auto limited = inverse_kinematics_ackermann(100.0, 100.0);
	expect(limited.valid && limited.saturated, "physical limits are reported");
	expect(std::isfinite(limited.steering_angle), "limited command remains finite");
	const double left_mps = limited.left_speed * 0.001 / (1.0 + WHEEL_BALANCE);
	const double right_mps = limited.right_speed * 0.001 / (1.0 - WHEEL_BALANCE);
	const double wheel_yaw = (right_mps - left_mps) / TRACK_REAR;
	const double steering_yaw = (left_mps + right_mps) * 0.5 *
		std::tan(limited.steering_angle) / WHEEL_BASE;
	expect(near(wheel_yaw, steering_yaw, 0.01),
		"steering saturation must preserve curvature within int16 wheel-speed quantization");

	const WheelSpeeds differential = {100, 0, 0, 200};
	const auto twist = forward_kinematics(differential);
	expect(twist.w_z > 0.0 && std::isfinite(twist.v_x), "differential yaw estimate");
	expect(std::isfinite(forward_kinematics_ackermann(differential, nan).w_z),
		"invalid steering feedback cannot poison odometry");

	OdometryPose pose = {0.0, 0.0, 0.0};
	odometry_integrate(pose, {1.0, 0.0, 0.0}, 0.008);
	expect(near(pose.x, 0.008), "odometry integration");
	odometry_integrate(pose, {1.0, 0.0, 0.0}, nan);
	odometry_integrate(pose, {1.0, 0.0, 0.0}, -1.0);
	expect(near(pose.x, 0.008) && std::isfinite(pose.θ), "invalid dt is ignored");

	std::cout << "All kinematics tests passed\n";
	return 0;
}
