#include "robot_can_gateway/can_protocol.hpp"

#include <cmath>

namespace robot_can_gateway
{
namespace protocol
{
namespace
{

static inline int16_t get_i16(const uint8_t *buf)
{
	return static_cast<int16_t>(static_cast<uint16_t>(buf[0]) |
		(static_cast<uint16_t>(buf[1]) << 8));
}

static inline uint16_t get_u16(const uint8_t *buf)
{
	return static_cast<uint16_t>(buf[0]) |
		(static_cast<uint16_t>(buf[1]) << 8);
}

static inline void put_i16(uint8_t *buf, int16_t value)
{
	buf[0] = static_cast<uint8_t>(value & 0xff);
	buf[1] = static_cast<uint8_t>((static_cast<uint16_t>(value) >> 8) & 0xff);
}

static inline void put_u16(uint8_t *buf, uint16_t value)
{
	buf[0] = static_cast<uint8_t>(value & 0xff);
	buf[1] = static_cast<uint8_t>((value >> 8) & 0xff);
}

static inline bool has_dlc(const struct can_frame &frame, uint8_t expected)
{
	return frame.can_dlc == expected;
}

} // namespace

uint8_t encode_motor_command(uint8_t *data_out, const MotorCommand &cmd)
{
	put_i16(&data_out[0], cmd.velocity_mm_s);
	put_i16(&data_out[2], cmd.omega_mrad_s);
	data_out[4] = cmd.sequence;
	data_out[5] = cmd.flags;
	return MOTOR_CMD_DLC;
}

uint8_t encode_estop(uint8_t *data_out, uint8_t state, uint8_t sequence)
{
	data_out[0] = state;
	data_out[1] = sequence;
	return ESTOP_DLC;
}

uint8_t encode_gimbal_command(uint8_t *data_out, const GimbalCommand &cmd)
{
	put_i16(&data_out[0], cmd.pan_deg_x100);
	put_i16(&data_out[2], cmd.tilt_deg_x100);
	data_out[4] = cmd.enabled;
	data_out[5] = cmd.sequence;
	data_out[6] = cmd.flags;
	return GIMBAL_CMD_DLC;
}

uint8_t encode_calib_command(uint8_t *data_out, const CalibCommandFrame &cmd)
{
	data_out[0] = cmd.opcode;
	data_out[1] = cmd.param;
	data_out[2] = static_cast<uint8_t>(cmd.value & 0xff);
	data_out[3] = static_cast<uint8_t>((static_cast<uint32_t>(cmd.value) >> 8) & 0xff);
	data_out[4] = static_cast<uint8_t>((static_cast<uint32_t>(cmd.value) >> 16) & 0xff);
	data_out[5] = static_cast<uint8_t>((static_cast<uint32_t>(cmd.value) >> 24) & 0xff);
	data_out[6] = cmd.sequence;
	data_out[7] = cmd.flags;
	return CALIB_CMD_DLC;
}

uint8_t encode_steer_test(uint8_t *data_out, const SteerTestCommand &cmd)
{
	put_i16(&data_out[0], cmd.steer_deg_x100);
	data_out[2] = cmd.sequence;
	data_out[3] = cmd.flags;
	return STEER_TEST_DLC;
}

uint8_t encode_steer_command(uint8_t *data_out, const SteerCommand &cmd)
{
	put_i16(&data_out[0], cmd.steer_deg_x100);
	data_out[2] = cmd.sequence;
	data_out[3] = cmd.flags;
	return STEER_CMD_DLC;
}

bool decode_calib_reply(const struct can_frame &frame, CalibReply &out)
{
	if (!has_dlc(frame, CALIB_REPLY_DLC)) return false;
	out.result = frame.data[0];
	out.opcode = frame.data[1];
	out.param = frame.data[2];
	out.sequence = frame.data[3];
	const uint32_t raw = static_cast<uint32_t>(frame.data[4]) |
		(static_cast<uint32_t>(frame.data[5]) << 8) |
		(static_cast<uint32_t>(frame.data[6]) << 16) |
		(static_cast<uint32_t>(frame.data[7]) << 24);
	out.value = static_cast<int32_t>(raw);
	return true;
}

bool decode_motor_speeds(const struct can_frame &frame, TwoWheelSpeeds &out)
{
	if (!has_dlc(frame, MOTOR_SPEED_DLC)) return false;
	out.left_mm_s = get_i16(&frame.data[0]);
	out.right_mm_s = get_i16(&frame.data[2]);
	out.sequence = frame.data[4];
	return true;
}

bool decode_motor_pwm(const struct can_frame &frame, TwoWheelPwm &out)
{
	if (!has_dlc(frame, MOTOR_PWM_DLC)) return false;
	out.left = get_i16(&frame.data[0]);
	out.right = get_i16(&frame.data[2]);
	out.sequence = frame.data[4];
	return true;
}

bool decode_imu_accel(const struct can_frame &frame, ImuAccelRaw &out)
{
	if (!has_dlc(frame, IMU_ACCEL_DLC)) return false;
	out.ax_raw = get_i16(&frame.data[0]);
	out.ay_raw = get_i16(&frame.data[2]);
	out.az_raw = get_i16(&frame.data[4]);
	out.sequence = frame.data[6];
	return true;
}

bool decode_imu_gyro_temp(const struct can_frame &frame, ImuGyroTempRaw &out)
{
	if (!has_dlc(frame, IMU_GYRO_TEMP_DLC)) return false;
	out.gx_raw = get_i16(&frame.data[0]);
	out.gy_raw = get_i16(&frame.data[2]);
	out.gz_raw = get_i16(&frame.data[4]);
	// The protocol defines signed centi-degrees Celsius, not the QMI raw word.
	out.temp_centi_c = get_i16(&frame.data[6]);
	return true;
}

bool decode_sys_status(const struct can_frame &frame, SysStatus &out)
{
	if (!has_dlc(frame, SYS_STATUS_DLC)) return false;
	out.flags = frame.data[0];
	out.fault_code = frame.data[1];
	out.battery_mv = get_u16(&frame.data[2]);
	out.sequence = frame.data[4];
	out.gimbal_enabled = frame.data[5];
	out.estop_token = frame.data[6];
	out.estop_state = frame.data[7];
	return true;
}

ImuAccelSI raw_to_si(const ImuAccelRaw &raw)
{
	constexpr float accel_lsb_per_g = 8192.0f;
	constexpr float gravity = 9.80665f;
	return {
		raw.ax_raw / accel_lsb_per_g * gravity,
		raw.ay_raw / accel_lsb_per_g * gravity,
		raw.az_raw / accel_lsb_per_g * gravity};
}

ImuGyroSI raw_to_si(const ImuGyroTempRaw &raw)
{
	constexpr float gyro_lsb_per_dps = 65.536f;
	constexpr float deg_to_rad = 0.01745329251994329577f;
	return {
		raw.gx_raw / gyro_lsb_per_dps * deg_to_rad,
		raw.gy_raw / gyro_lsb_per_dps * deg_to_rad,
		raw.gz_raw / gyro_lsb_per_dps * deg_to_rad,
		raw.temp_centi_c / 100.0f};
}

bool is_known_telemetry_id(uint32_t can_id)
{
	switch (can_id & CAN_SFF_MASK) {
	case CAN_ID_MOTOR_SPEED:
	case CAN_ID_MOTOR_PWM:
	case CAN_ID_IMU_ACCEL:
	case CAN_ID_IMU_GYRO_TEMP:
	case CAN_ID_SYS_STATUS:
	case CAN_ID_CALIB_REPLY:
		return true;
	default:
		return false;
	}
}

uint8_t expected_dlc(uint32_t can_id)
{
	switch (can_id & CAN_SFF_MASK) {
	case CAN_ID_MOTOR_CMD: return MOTOR_CMD_DLC;
	case CAN_ID_ESTOP: return ESTOP_DLC;
	case CAN_ID_GIMBAL_CMD: return GIMBAL_CMD_DLC;
	case CAN_ID_CALIB_CMD: return CALIB_CMD_DLC;
	case CAN_ID_STEER_TEST: return STEER_TEST_DLC;
	case CAN_ID_STEER_CMD: return STEER_CMD_DLC;
	case CAN_ID_MOTOR_SPEED: return MOTOR_SPEED_DLC;
	case CAN_ID_MOTOR_PWM: return MOTOR_PWM_DLC;
	case CAN_ID_IMU_ACCEL: return IMU_ACCEL_DLC;
	case CAN_ID_IMU_GYRO_TEMP: return IMU_GYRO_TEMP_DLC;
	case CAN_ID_SYS_STATUS: return SYS_STATUS_DLC;
	case CAN_ID_CALIB_REPLY: return CALIB_REPLY_DLC;
	default: return 0;
	}
}

const char *can_id_name(uint32_t can_id)
{
	switch (can_id & CAN_SFF_MASK) {
	case CAN_ID_MOTOR_CMD: return "0x101 MotorCmd";
	case CAN_ID_ESTOP: return "0x102 E-Stop";
	case CAN_ID_GIMBAL_CMD: return "0x103 GimbalCmd";
	case CAN_ID_CALIB_CMD: return "0x104 CalibCmd";
	case CAN_ID_STEER_TEST: return "0x105 SteerTest";
	case CAN_ID_STEER_CMD: return "0x106 SteerCmd";
	case CAN_ID_MOTOR_SPEED: return "0x201 Speeds";
	case CAN_ID_MOTOR_PWM: return "0x202 PWM";
	case CAN_ID_IMU_ACCEL: return "0x203 Accel";
	case CAN_ID_IMU_GYRO_TEMP: return "0x204 Gyro+Temp";
	case CAN_ID_SYS_STATUS: return "0x205 Status+Battery";
	case CAN_ID_CALIB_REPLY: return "0x206 CalibReply";
	default: return "unknown";
	}
}

} // namespace protocol
} // namespace robot_can_gateway
