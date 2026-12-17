#include "robot_can_gateway/can_protocol.hpp"

#include <array>
#include <cstdint>

namespace protocol = robot_can_gateway::protocol;

int main()
{
	std::array<uint8_t, protocol::MOTOR_CMD_DLC> command_bytes{};
	const protocol::MotorCommand command{-321, 1234, 0x5a, protocol::CMD_FLAG_VALID};
	const std::array<uint8_t, 6> expected_command{0xbf, 0xfe, 0xd2, 0x04, 0x5a, 0x01};
	if (protocol::encode_motor_command(command_bytes.data(), command) != protocol::MOTOR_CMD_DLC ||
		command_bytes != expected_command) return 1;

	struct can_frame frame{};
	frame.can_id = protocol::CAN_ID_MOTOR_SPEED;
	frame.can_dlc = protocol::MOTOR_SPEED_DLC;
	frame.data[0] = 0x00;
	frame.data[1] = 0x80; // INT16_MIN
	frame.data[2] = 0xff;
	frame.data[3] = 0x7f; // INT16_MAX
	frame.data[4] = 0x2a;
	protocol::TwoWheelSpeeds speeds{};
	if (!protocol::decode_motor_speeds(frame, speeds) ||
		speeds.left_mm_s != INT16_MIN || speeds.right_mm_s != INT16_MAX ||
		speeds.sequence != 0x2a) return 2;
	frame.can_dlc = protocol::MOTOR_SPEED_DLC - 1;
	if (protocol::decode_motor_speeds(frame, speeds)) return 3;

	std::array<uint8_t, protocol::GIMBAL_CMD_DLC> gimbal_bytes{};
	const protocol::GimbalCommand gimbal{-450, 2500, 1, 0xa5, protocol::CMD_FLAG_VALID};
	const std::array<uint8_t, 7> expected_gimbal{0x3e, 0xfe, 0xc4, 0x09, 1, 0xa5, 1};
	if (protocol::encode_gimbal_command(gimbal_bytes.data(), gimbal) != protocol::GIMBAL_CMD_DLC ||
		gimbal_bytes != expected_gimbal) return 4;

	frame = {};
	frame.can_id = protocol::CAN_ID_IMU_ACCEL;
	frame.can_dlc = protocol::IMU_ACCEL_DLC;
	frame.data[0] = 0x00;
	frame.data[1] = 0x80;
	frame.data[2] = 0xff;
	frame.data[3] = 0x7f;
	frame.data[6] = 0x7e;
	protocol::ImuAccelRaw accel{};
	if (!protocol::decode_imu_accel(frame, accel) || accel.ax_raw != INT16_MIN ||
		accel.ay_raw != INT16_MAX || accel.sequence != 0x7e) return 5;

	frame = {};
	frame.can_id = protocol::CAN_ID_IMU_GYRO_TEMP;
	frame.can_dlc = protocol::IMU_GYRO_TEMP_DLC;
	frame.data[0] = 0x01;
	frame.data[1] = 0x00;
	frame.data[2] = 0x02;
	frame.data[3] = 0x00;
	frame.data[4] = 0x03;
	frame.data[5] = 0x00;
	frame.data[6] = 0xc4;
	frame.data[7] = 0x09;
	protocol::ImuGyroTempRaw gyro{};
	if (!protocol::decode_imu_gyro_temp(frame, gyro) || gyro.gx_raw != 1 ||
		gyro.gy_raw != 2 || gyro.gz_raw != 3 || gyro.temp_centi_c != 2500) return 6;

	frame = {};
	frame.can_id = protocol::CAN_ID_SYS_STATUS;
	frame.can_dlc = protocol::SYS_STATUS_DLC;
	frame.data[0] = protocol::SYS_FLAG_ESTOP | protocol::SYS_FLAG_IMU_READY;
	frame.data[1] = 0;
	frame.data[2] = 0x88;
	frame.data[3] = 0x13;
	frame.data[4] = 0x33;
	frame.data[5] = 1;
	frame.data[6] = 0x44;
	frame.data[7] = protocol::ESTOP_STATE_ENGAGED;
	protocol::SysStatus status{};
	if (!protocol::decode_sys_status(frame, status) || status.flags != frame.data[0] ||
		status.battery_mv != 5000 || status.sequence != 0x33 ||
		status.gimbal_enabled != 1 || status.estop_token != 0x44 ||
		status.estop_state != protocol::ESTOP_STATE_ENGAGED) return 7;

	std::array<uint8_t, protocol::CALIB_CMD_DLC> calib_bytes{};
	const protocol::CalibCommandFrame calib_cmd{
		protocol::CALIB_OP_SET, 13, 0x12345678, 0x5a, protocol::CMD_FLAG_VALID};
	const std::array<uint8_t, 8> expected_calib{
		1, 13, 0x78, 0x56, 0x34, 0x12, 0x5a, 0x01};
	if (protocol::encode_calib_command(calib_bytes.data(), calib_cmd) != protocol::CALIB_CMD_DLC ||
		calib_bytes != expected_calib) return 9;

	std::array<uint8_t, protocol::STEER_TEST_DLC> steer_bytes{};
	const protocol::SteerTestCommand steer_cmd{-2500, 0x7e, protocol::CMD_FLAG_VALID};
	const std::array<uint8_t, 4> expected_steer{0x3c, 0xf6, 0x7e, 0x01};
	if (protocol::encode_steer_test(steer_bytes.data(), steer_cmd) != protocol::STEER_TEST_DLC ||
		steer_bytes != expected_steer) return 10;

	std::array<uint8_t, protocol::STEER_CMD_DLC> estop_steer_bytes{};
	const protocol::SteerCommand estop_steer_cmd{1250, 0x7f, protocol::CMD_FLAG_VALID};
	const std::array<uint8_t, 4> expected_estop_steer{0xe2, 0x04, 0x7f, 0x01};
	if (protocol::encode_steer_command(estop_steer_bytes.data(), estop_steer_cmd) !=
		protocol::STEER_CMD_DLC || estop_steer_bytes != expected_estop_steer) return 14;

	frame = {};
	frame.can_id = protocol::CAN_ID_CALIB_REPLY;
	frame.can_dlc = protocol::CALIB_REPLY_DLC;
	frame.data[0] = protocol::CALIB_RESULT_OK;
	frame.data[1] = protocol::CALIB_OP_STEER_TEST;
	frame.data[2] = 0;
	frame.data[3] = 0x7e;
	frame.data[4] = 0xdc;
	frame.data[5] = 0x05;
	protocol::CalibReply calib_reply{};
	if (!protocol::decode_calib_reply(frame, calib_reply) ||
		calib_reply.result != protocol::CALIB_RESULT_OK ||
		calib_reply.opcode != protocol::CALIB_OP_STEER_TEST ||
		calib_reply.sequence != 0x7e || calib_reply.value != 1500) return 11;
	frame.can_dlc = protocol::CALIB_REPLY_DLC - 1;
	if (protocol::decode_calib_reply(frame, calib_reply)) return 12;
	if (!protocol::is_known_telemetry_id(protocol::CAN_ID_CALIB_REPLY) ||
		protocol::expected_dlc(protocol::CAN_ID_CALIB_CMD) != protocol::CALIB_CMD_DLC ||
		protocol::expected_dlc(protocol::CAN_ID_STEER_TEST) != protocol::STEER_TEST_DLC ||
		protocol::expected_dlc(protocol::CAN_ID_STEER_CMD) != protocol::STEER_CMD_DLC ||
		protocol::expected_dlc(protocol::CAN_ID_CALIB_REPLY) != protocol::CALIB_REPLY_DLC) return 13;

	if (protocol::CAN_ID_MOTOR_CMD != 0x101 || protocol::MOTOR_CMD_DLC != 6 ||
		protocol::CAN_ID_ESTOP != 0x102 || protocol::ESTOP_DLC != 2 ||
		protocol::CAN_ID_GIMBAL_CMD != 0x103 || protocol::GIMBAL_CMD_DLC != 7 ||
		protocol::CAN_ID_MOTOR_SPEED != 0x201 || protocol::MOTOR_SPEED_DLC != 5 ||
		protocol::CAN_ID_MOTOR_PWM != 0x202 || protocol::MOTOR_PWM_DLC != 5 ||
		protocol::CAN_ID_IMU_ACCEL != 0x203 || protocol::IMU_ACCEL_DLC != 7 ||
		protocol::CAN_ID_IMU_GYRO_TEMP != 0x204 || protocol::IMU_GYRO_TEMP_DLC != 8 ||
		protocol::CAN_ID_SYS_STATUS != 0x205 || protocol::SYS_STATUS_DLC != 8) return 8;
}
