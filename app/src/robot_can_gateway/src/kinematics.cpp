#include "robot_can_gateway/kinematics.hpp"

#include <algorithm>
#include <cmath>

namespace robot_can_gateway
{

VehicleTwist forward_kinematics(const WheelSpeeds &ws, double track_width_m)
{
	const double v_left = ws.left_mm_s / 1000.0;
	const double v_right = ws.right_mm_s / 1000.0;
	VehicleTwist twist{};
	twist.v_x = (v_left + v_right) * 0.5;
	twist.v_y = 0.0;
	twist.w_z = (v_right - v_left) / track_width_m;
	return twist;
}

WheelSpeeds inverse_kinematics(double v_x, double w_z, double track_width_m)
{
	// Rear driven wheels of the Ackermann platform: translate body velocity and
	// yaw rate to left/right rear wheel ground speeds using the track width.
	const double half_track = track_width_m * 0.5;
	const double left = std::clamp((v_x - w_z * half_track) * 1000.0,
		-2000.0, 2000.0);
	const double right = std::clamp((v_x + w_z * half_track) * 1000.0,
		-2000.0, 2000.0);
	return {static_cast<int16_t>(std::lround(left)),
		static_cast<int16_t>(std::lround(right))};
}

void odometry_integrate(OdometryPose &pose, const VehicleTwist &twist, double dt)
{
	const double dtheta = twist.w_z * dt;
	const double mid_theta = pose.theta + dtheta * 0.5;
	pose.x += twist.v_x * std::cos(mid_theta) * dt;
	pose.y += twist.v_x * std::sin(mid_theta) * dt;
	pose.theta = std::remainder(pose.theta + dtheta, 2.0 * M_PI);
}

} // namespace robot_can_gateway
