#pragma once

#include <cstdint>

namespace robot_can_gateway
{

// ═══════════════════════════════════════════════════════════════
// 阿克曼底盘几何参数（卷尺实测，与 urdf/robot.xacro 保持一致）
// ═══════════════════════════════════════════════════════════════

constexpr double WHEEL_BASE     = 0.176;	// 前后轴距 (m)
constexpr double TRACK_REAR     = 0.1664;	// 后轮轮距 (m)
constexpr double WHEEL_RADIUS   = 0.0375;	// 车轮半径 (m)
constexpr double STEERING_LIMIT = 1.222;	// 前轮最大转角 (rad, ≈70°)
constexpr double GEAR_RATIO     = 30.0;		// 电机减速比
constexpr double ODOMETRY_DT    = 1.0 / 125.0;	// odom 积分周期 (s)

// 后轮左右有效半径不对称补偿。正值 → 左侧增益、右侧衰减。
constexpr double WHEEL_BALANCE  = 0.005;

// ═══════════════════════════════════════════════════════════════
// 轮速 / 底盘速度
// ═══════════════════════════════════════════════════════════════

struct WheelSpeeds {
	int16_t m1;	// M1 LB left-back   (驱动轮)
	int16_t m2;	// M2 LF left-front  (实车为转向轮，此处保持 0)
	int16_t m3;	// M3 RF right-front (实车为转向轮，此处保持 0)
	int16_t m4;	// M4 RB right-back  (驱动轮)
};

struct VehicleTwist {
	double v_x;	// 前进速度 (m/s)
	double v_y;	// 横向速度，阿克曼恒为 0
	double w_z;	// 偏航角速度 (rad/s)
};

/// 底盘速度 → 阿克曼转向角 + 后轮轮速
struct AckermannCommand {
	double steering_angle;	// 前轮转角 (rad)，正值左转
	int16_t left_speed;	// 左后轮目标 (mm/s)
	int16_t right_speed;	// 右后轮目标 (mm/s)
};

// ═══════════════════════════════════════════════════════════════
// 运动学
// ═══════════════════════════════════════════════════════════════

/// 阿克曼逆解：Twist → 转向角 + 左右后轮速度。
/// 采用自行车模型：steering = atan(w_z * L / v_x)，
/// 低速时对 v_x 做保护，避免除零导致转角发散。
AckermannCommand inverse_kinematics_ackermann(double v_x, double w_z);

/// 由后轮转速 + 转向角推算底盘 Twist（正解）。
/// 实车后轮转速来自 STM32 的 0x201 帧。
VehicleTwist forward_kinematics_ackermann(
	const WheelSpeeds &ws, double steering_angle);

/// 由后轮差速推算等效偏航角速度（无转向角反馈时的退化方案）。
/// 阿克曼底盘转弯时内外轮速差对应 yaw rate，仅用后轮即可估算。
VehicleTwist forward_kinematics(const WheelSpeeds &ws);

// ═══════════════════════════════════════════════════════════════
// 里程计积分
// ═══════════════════════════════════════════════════════════════

struct OdometryPose {
	double x;
	double y;
	double θ;
};

void odometry_integrate(OdometryPose &pose, const VehicleTwist &twist, double dt);

} // namespace robot_can_gateway
