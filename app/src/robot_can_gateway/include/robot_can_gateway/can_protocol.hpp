#pragma once

#include <cstdint>
#include <linux/can.h>

namespace robot_can_gateway
{
namespace protocol
{

// Protocol v6 (backward-compatible extension of v5: 0x101..0x105 and
// 0x201..0x206 unchanged).
// v5 adds runtime calibration: 0x104 CalibCmd, 0x105 SteerTest, 0x206 CalibReply.
// v6 adds 0x106 SteerCmd: steering angle while E-stop is active. E-stop latches
// the drive motors only; the gimbal and steering stay controllable.
constexpr uint32_t CAN_ID_MOTOR_CMD = 0x101;  // host -> MCU, DLC 6
constexpr uint32_t CAN_ID_ESTOP = 0x102;      // host -> MCU, DLC 2
constexpr uint32_t CAN_ID_GIMBAL_CMD = 0x103; // host -> MCU, DLC 7
constexpr uint32_t CAN_ID_CALIB_CMD = 0x104;  // host -> MCU, DLC 8
constexpr uint32_t CAN_ID_STEER_TEST = 0x105; // host -> MCU, DLC 4
constexpr uint32_t CAN_ID_STEER_CMD = 0x106;  // host -> MCU, DLC 4 (E-stop only)
constexpr uint32_t CAN_ID_MOTOR_SPEED = 0x201; // MCU -> host, DLC 5
constexpr uint32_t CAN_ID_MOTOR_PWM = 0x202;   // MCU -> host, DLC 5
constexpr uint32_t CAN_ID_IMU_ACCEL = 0x203;   // MCU -> host, DLC 7
constexpr uint32_t CAN_ID_IMU_GYRO_TEMP = 0x204; // MCU -> host, DLC 8
constexpr uint32_t CAN_ID_SYS_STATUS = 0x205;  // MCU -> host, DLC 8
constexpr uint32_t CAN_ID_CALIB_REPLY = 0x206; // MCU -> host, DLC 8

constexpr uint8_t MOTOR_CMD_DLC = 6;
constexpr uint8_t ESTOP_DLC = 2;
constexpr uint8_t GIMBAL_CMD_DLC = 7;
constexpr uint8_t CALIB_CMD_DLC = 8;
constexpr uint8_t STEER_TEST_DLC = 4;
constexpr uint8_t STEER_CMD_DLC = 4;
constexpr uint8_t MOTOR_SPEED_DLC = 5;
constexpr uint8_t MOTOR_PWM_DLC = 5;
constexpr uint8_t IMU_ACCEL_DLC = 7;
constexpr uint8_t IMU_GYRO_TEMP_DLC = 8;
constexpr uint8_t SYS_STATUS_DLC = 8;
constexpr uint8_t CALIB_REPLY_DLC = 8;

// 0x104 opcodes. STEER_TEST is carried on 0x105 and echoed as opcode 8.
constexpr uint8_t CALIB_OP_SET = 1;
constexpr uint8_t CALIB_OP_GET = 2;
constexpr uint8_t CALIB_OP_SAVE = 3;
constexpr uint8_t CALIB_OP_DEFAULTS = 4;
constexpr uint8_t CALIB_OP_RAW_SERVO = 5;
constexpr uint8_t CALIB_OP_SESSION = 6;
constexpr uint8_t CALIB_OP_END = 7;
constexpr uint8_t CALIB_OP_STEER_TEST = 8;

// 0x206 result codes.
constexpr uint8_t CALIB_RESULT_OK = 0;
constexpr uint8_t CALIB_RESULT_UNKNOWN_PARAM = 1;
constexpr uint8_t CALIB_RESULT_INVALID_VALUE = 2;
constexpr uint8_t CALIB_RESULT_FLASH_ERROR = 3;
constexpr uint8_t CALIB_RESULT_REJECTED_MOVING = 4;
constexpr uint8_t CALIB_RESULT_BAD_FRAME = 5;
constexpr uint8_t CALIB_RESULT_NOT_ACTIVE = 6;

// Parameter IDs shared with stm32/self-prj/Core/Inc/calib.h.
constexpr uint8_t CALIB_PARAM_FIRST = 1;
constexpr uint8_t CALIB_PARAM_LAST = 23;
constexpr uint8_t CALIB_AXIS_TILT = 1;
constexpr uint8_t CALIB_AXIS_PAN = 2;
constexpr uint8_t CALIB_AXIS_STEER = 3;

constexpr uint8_t CMD_FLAG_VALID = 1u << 0;
// 0x102 byte0 command codes (host -> MCU).
constexpr uint8_t ESTOP_ENGAGE = 0x01;
constexpr uint8_t ESTOP_RELEASE = 0x02;
// 0x205 byte7 E-stop state (MCU -> host). Distinct concepts: a command code
// says what the host wants, a state says which transaction the MCU is in.
constexpr uint8_t ESTOP_STATE_BOOT = 0;      // reset / overflow: no armed session
constexpr uint8_t ESTOP_STATE_ENGAGED = 1;   // stop latched, releasable with token+1
constexpr uint8_t ESTOP_STATE_RELEASED = 2;  // release token acknowledged
constexpr uint8_t SYS_FLAG_ESTOP = 1u << 0;
constexpr uint8_t SYS_FLAG_FAULT = 1u << 1;
constexpr uint8_t SYS_FLAG_IMU_READY = 1u << 2;
constexpr uint8_t SYS_FLAG_BATTERY_VALID = 1u << 3;
constexpr uint8_t SYS_FLAG_CMD_TIMEOUT = 1u << 4;
constexpr uint8_t SYS_FLAG_MASK = SYS_FLAG_ESTOP | SYS_FLAG_FAULT |
	SYS_FLAG_IMU_READY | SYS_FLAG_BATTERY_VALID | SYS_FLAG_CMD_TIMEOUT;

struct MotorCommand
{
	int16_t velocity_mm_s;
	int16_t omega_mrad_s;
	uint8_t sequence;
	uint8_t flags;
};

struct GimbalCommand
{
	int16_t pan_deg_x100;
	int16_t tilt_deg_x100;
	uint8_t enabled;
	uint8_t sequence;
	uint8_t flags;
};

struct TwoWheelSpeeds
{
	int16_t left_mm_s;
	int16_t right_mm_s;
	uint8_t sequence;
};

struct TwoWheelPwm
{
	int16_t left;
	int16_t right;
	uint8_t sequence;
};

struct ImuAccelRaw
{
	int16_t ax_raw;
	int16_t ay_raw;
	int16_t az_raw;
	uint8_t sequence;
};

struct ImuGyroTempRaw
{
	int16_t gx_raw;
	int16_t gy_raw;
	int16_t gz_raw;
	int16_t temp_centi_c;
};

struct SysStatus
{
	uint8_t flags;
	uint8_t fault_code;
	uint16_t battery_mv;
	uint8_t sequence;
	uint8_t gimbal_enabled;
	uint8_t estop_token; // current stop event; release must use token + 1
	uint8_t estop_state; // 0 boot/overflow, 1 engaged, 2 release acknowledged
};

struct CalibCommandFrame
{
	uint8_t opcode;
	uint8_t param; // parameter id, or raw-servo axis
	int32_t value;
	uint8_t sequence;
	uint8_t flags;
};

struct CalibReply
{
	uint8_t result;
	uint8_t opcode;
	uint8_t param;
	uint8_t sequence;
	int32_t value;
};

struct SteerTestCommand
{
	int16_t steer_deg_x100;
	uint8_t sequence;
	uint8_t flags;
};

struct SteerCommand
{
	int16_t steer_deg_x100;
	uint8_t sequence;
	uint8_t flags;
};

struct ImuAccelSI
{
	float ax;
	float ay;
	float az;
};

struct ImuGyroSI
{
	float gx; // rad/s
	float gy;
	float gz;
	float temperature_c;
};

// All multibyte fields are signed/unsigned 16-bit little-endian as named.
uint8_t encode_motor_command(uint8_t *data_out, const MotorCommand &cmd);
uint8_t encode_estop(uint8_t *data_out, uint8_t state, uint8_t sequence);
uint8_t encode_gimbal_command(uint8_t *data_out, const GimbalCommand &cmd);
uint8_t encode_calib_command(uint8_t *data_out, const CalibCommandFrame &cmd);
uint8_t encode_steer_test(uint8_t *data_out, const SteerTestCommand &cmd);
uint8_t encode_steer_command(uint8_t *data_out, const SteerCommand &cmd);

bool decode_motor_speeds(const struct can_frame &frame, TwoWheelSpeeds &out);
bool decode_motor_pwm(const struct can_frame &frame, TwoWheelPwm &out);
bool decode_imu_accel(const struct can_frame &frame, ImuAccelRaw &out);
bool decode_imu_gyro_temp(const struct can_frame &frame, ImuGyroTempRaw &out);
bool decode_sys_status(const struct can_frame &frame, SysStatus &out);
bool decode_calib_reply(const struct can_frame &frame, CalibReply &out);

ImuAccelSI raw_to_si(const ImuAccelRaw &raw);
ImuGyroSI raw_to_si(const ImuGyroTempRaw &raw);

bool is_known_telemetry_id(uint32_t can_id);
uint8_t expected_dlc(uint32_t can_id);
const char *can_id_name(uint32_t can_id);

} // namespace protocol
} // namespace robot_can_gateway
