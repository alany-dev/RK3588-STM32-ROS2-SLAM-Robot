#pragma once

#include <cstdint>

namespace robot_can_gateway
{

// Physical dimensions shared with the Ackermann MCU model.
constexpr double TRACK_WIDTH = 0.195;  // m, left/right driven wheel center distance
constexpr double WHEELBASE = 0.218;    // m, front/rear axle distance
constexpr double WHEEL_RADIUS = 0.0325; // m, 65 mm wheel archive value
constexpr double GEAR_RATIO = 30.0;
constexpr double ODOMETRY_DT = 1.0 / 125.0;
constexpr double WHEEL_BALANCE = 0.0; // no unvalidated asymmetry compensation

struct WheelSpeeds
{
	int16_t left_mm_s;
	int16_t right_mm_s;
};

struct VehicleTwist
{
	double v_x;
	double v_y;
	double w_z;
};

VehicleTwist forward_kinematics(const WheelSpeeds &ws,
	double track_width_m = TRACK_WIDTH);
WheelSpeeds inverse_kinematics(double v_x, double w_z,
	double track_width_m = TRACK_WIDTH);

struct OdometryPose
{
	double x;
	double y;
	double theta;
};

void odometry_integrate(OdometryPose &pose, const VehicleTwist &twist, double dt);

} // namespace robot_can_gateway
