#include "robot_can_gateway/kinematics.hpp"

#include <algorithm>
#include <cmath>

namespace robot_can_gateway
{
namespace
{

int16_t to_mm_s(double value)
{
	return static_cast<int16_t>(std::clamp(value * 1000.0, -32768.0, 32767.0));
}

double left_feedback(int16_t speed)
{
	return speed / 1000.0 / (1.0 + WHEEL_BALANCE);
}

double right_feedback(int16_t speed)
{
	return speed / 1000.0 / (1.0 - WHEEL_BALANCE);
}

} // namespace

AckermannCommand inverse_kinematics_ackermann(double v_x, double w_z)
{
	AckermannCommand cmd = {0.0, 0, 0, false, false};
	if (!std::isfinite(v_x) || !std::isfinite(w_z)) return cmd;
	// This Ackermann chassis cannot rotate about its centre with zero wheel speed.
	if (std::fabs(v_x) < 1e-6 && std::fabs(w_z) > 1e-6) return cmd;

	cmd.valid = true;
	const double limited_v = std::clamp(v_x, -MAX_LINEAR_SPEED, MAX_LINEAR_SPEED);
	double limited_w = std::clamp(w_z, -MAX_ANGULAR_SPEED, MAX_ANGULAR_SPEED);
	cmd.saturated = limited_v != v_x || limited_w != w_z;

	if (std::fabs(limited_v) < 1e-6) {
		cmd.steering_angle = 0.0;
	} else {
		const double raw_angle = std::atan(limited_w * WHEEL_BASE / limited_v);
		const double max_yaw = std::fabs(limited_v) * std::tan(STEERING_LIMIT) / WHEEL_BASE;
		if (std::fabs(raw_angle) > STEERING_LIMIT) {
			limited_w = std::clamp(limited_w, -max_yaw, max_yaw);
			cmd.saturated = true;
		}
		cmd.steering_angle = std::atan(limited_w * WHEEL_BASE / limited_v);
	}

	// Rear axle centre travels at v_x; each rear wheel has its own path radius.
	const double v_left = limited_v - limited_w * TRACK_REAR * 0.5;
	const double v_right = limited_v + limited_w * TRACK_REAR * 0.5;
	cmd.left_speed = to_mm_s(v_left * (1.0 + WHEEL_BALANCE));
	cmd.right_speed = to_mm_s(v_right * (1.0 - WHEEL_BALANCE));
	return cmd;
}

VehicleTwist forward_kinematics_ackermann(
	const WheelSpeeds &ws, double steering_angle)
{
	VehicleTwist t = {
		(left_feedback(ws.m1) + right_feedback(ws.m4)) * 0.5, 0.0, 0.0};
	if (!std::isfinite(steering_angle)) return t;
	const double angle = std::clamp(steering_angle, -STEERING_LIMIT, STEERING_LIMIT);
	t.w_z = t.v_x * std::tan(angle) / WHEEL_BASE;
	return t;
}

VehicleTwist forward_kinematics(const WheelSpeeds &ws)
{
	const double v_left = left_feedback(ws.m1);
	const double v_right = right_feedback(ws.m4);
	return {(v_left + v_right) * 0.5, 0.0, (v_right - v_left) / TRACK_REAR};
}

void odometry_integrate(OdometryPose &pose, const VehicleTwist &twist, double dt)
{
	if (!std::isfinite(dt) || dt <= 0.0 || !std::isfinite(twist.v_x) ||
		!std::isfinite(twist.v_y) || !std::isfinite(twist.w_z)) return;
	const double dtheta = twist.w_z * dt;
	const double mid_theta = pose.θ + dtheta * 0.5;
	pose.x += (twist.v_x * std::cos(mid_theta) -
		twist.v_y * std::sin(mid_theta)) * dt;
	pose.y += (twist.v_x * std::sin(mid_theta) +
		twist.v_y * std::cos(mid_theta)) * dt;
	pose.θ = std::remainder(pose.θ + dtheta, 2.0 * M_PI);
}

} // namespace robot_can_gateway
