#include "robot_can_gateway/kinematics.hpp"

#include <algorithm>
#include <cmath>

namespace robot_can_gateway
{

namespace
{
// 低于该速度时转角计算改用最小速度做分母，避免 atan 发散
constexpr double kMinSpeedForSteering = 0.02;  // m/s
}  // namespace

AckermannCommand inverse_kinematics_ackermann(double v_x, double w_z)
{
	AckermannCommand cmd = {};

	// 转角：自行车模型 steering = atan(w_z * L / v_x)
	// 低速时用符号化最小速度，保证原地转向也能给出饱和转角
	if (std::fabs(w_z) < 1e-6) {
		cmd.steering_angle = 0.0;
	} else {
		const double speed = std::max(std::fabs(v_x), kMinSpeedForSteering);
		cmd.steering_angle = std::atan(w_z * WHEEL_BASE / speed);
		// 倒车时转角符号反转
		if (v_x < 0.0) cmd.steering_angle = -cmd.steering_angle;
	}
	cmd.steering_angle = std::clamp(
		cmd.steering_angle, -STEERING_LIMIT, STEERING_LIMIT);

	// 后轮线速度：阿克曼转弯时后轴中心速度即为 v_x，
	// 左右后轮因转弯半径不同而有细微差异（可忽略），此处取同速。
	double v_left = v_x * (1.0 + WHEEL_BALANCE);
	double v_right = v_x * (1.0 - WHEEL_BALANCE);

	cmd.left_speed = static_cast<int16_t>(
		std::clamp(v_left * 1000.0, -32768.0, 32767.0));
	cmd.right_speed = static_cast<int16_t>(
		std::clamp(v_right * 1000.0, -32768.0, 32767.0));

	return cmd;
}

VehicleTwist forward_kinematics_ackermann(
	const WheelSpeeds &ws, double steering_angle)
{
	// 后轮平均速度即底盘纵向速度
	double v_L = ws.m1 / 1000.0;
	double v_R = ws.m4 / 1000.0;
	v_L *= (1.0 + WHEEL_BALANCE);
	v_R *= (1.0 - WHEEL_BALANCE);

	VehicleTwist t = {};
	t.v_x = (v_L + v_R) / 2.0;
	t.v_y = 0.0;

	// 自行车模型：w_z = v_x * tan(steering) / L
	if (std::fabs(t.v_x) > 1e-6) {
		t.w_z = t.v_x * std::tan(steering_angle) / WHEEL_BASE;
	} else {
		t.w_z = 0.0;
	}
	return t;
}

VehicleTwist forward_kinematics(const WheelSpeeds &ws)
{
	// 无转向角反馈时的退化方案：用后轮差速估算 yaw rate。
	// 阿克曼转弯时内外后轮速差 Δv 与 yaw rate 的关系：
	//   w_z ≈ Δv / track
	double v_L = ws.m1 / 1000.0;
	double v_R = ws.m4 / 1000.0;
	v_L *= (1.0 + WHEEL_BALANCE);
	v_R *= (1.0 - WHEEL_BALANCE);

	VehicleTwist t = {};
	t.v_x = (v_L + v_R) / 2.0;
	t.v_y = 0.0;
	t.w_z = (v_R - v_L) / TRACK_REAR;
	return t;
}

void odometry_integrate(OdometryPose &pose, const VehicleTwist &twist, double dt)
{
	const double dtheta = twist.w_z * dt;
	pose.θ += dtheta;

	// 中点积分，比欧拉法在转弯时更准
	const double half = dtheta / 2.0;
	pose.x += twist.v_x * std::cos(pose.θ - half) * dt;
	pose.y += twist.v_x * std::sin(pose.θ - half) * dt;

	// 归一化到 [-π, π]
	pose.θ = std::fmod(pose.θ + M_PI, 2.0 * M_PI);
	if (pose.θ < 0.0) pose.θ += 2.0 * M_PI;
	pose.θ -= M_PI;
}

} // namespace robot_can_gateway
