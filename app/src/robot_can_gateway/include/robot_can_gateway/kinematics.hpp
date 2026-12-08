#pragma once

#include <cstdint>

namespace robot_can_gateway
{

constexpr double WHEEL_BASE = 0.176;
constexpr double TRACK_REAR = 0.1664;
constexpr double WHEEL_RADIUS = 0.0375;
constexpr double STEERING_LIMIT = 1.222;
constexpr double GEAR_RATIO = 30.0;
constexpr double MAX_LINEAR_SPEED = 2.0;     // m/s, also fits protocol int16 mm/s
constexpr double MAX_ANGULAR_SPEED = 4.0;    // rad/s
constexpr double MAX_ODOMETRY_DT = 0.1;      // longer gaps are discontinuities

// Effective-radius calibration: command = physical * (1 +/- balance), therefore
// feedback compensation is division by the same gains, not multiplication.
constexpr double WHEEL_BALANCE = 0.005;

struct WheelSpeeds {
	int16_t m1;
	int16_t m2;
	int16_t m3;
	int16_t m4;
};

struct VehicleTwist {
	double v_x;
	double v_y;
	double w_z;
};

struct AckermannCommand {
	double steering_angle;
	int16_t left_speed;
	int16_t right_speed;
	bool valid;      // false for non-finite input and zero-translation rotation
	bool saturated;  // input was limited or steering reached its mechanical limit
};

// Finite Twist -> rear-wheel speeds with curvature-dependent inner/outer speeds.
AckermannCommand inverse_kinematics_ackermann(double v_x, double w_z);

// Requires measured steering. Never call this with a commanded steering angle.
VehicleTwist forward_kinematics_ackermann(
	const WheelSpeeds &ws, double steering_angle);

// Conservative estimate when steering feedback is absent. Yaw is inferred from
// corrected rear-wheel differential; covariance must reflect model uncertainty.
VehicleTwist forward_kinematics(const WheelSpeeds &ws);

struct OdometryPose {
	double x;
	double y;
	double θ;
};

// Invalid/non-finite/non-positive dt is ignored. Callers handle long gaps.
void odometry_integrate(OdometryPose &pose, const VehicleTwist &twist, double dt);

} // namespace robot_can_gateway
