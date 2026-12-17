#ifndef __CAN_PROTOCOL_H__
#define __CAN_PROTOCOL_H__

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include "main.h"
#include "can.h"

// Protocol v6 (backward-compatible extension of v5):
// Host control: 0x101 velocity, 0x102 explicit E-stop, 0x103 gimbal,
//                0x104 calibration command, 0x105 steering angle test,
//                0x106 steering command (honoured only while E-stop is active).
// MCU telemetry: 0x201..0x205, 0x206 calibration reply. Standard data frames.
#define CAN_ID_MOTOR_CMD	0x101
#define CAN_ID_ESTOP		0x102
#define CAN_ID_GIMBAL_CMD	0x103
#define CAN_ID_CALIB_CMD	0x104
#define CAN_ID_STEER_TEST	0x105
#define CAN_ID_STEER_CMD	0x106
#define CAN_ID_MOTOR_SPEED	0x201
#define CAN_ID_MOTOR_PWM	0x202
#define CAN_ID_IMU_ACCEL	0x203
#define CAN_ID_IMU_GYRO_TEMP	0x204
#define CAN_ID_SYS_STATUS	0x205
#define CAN_ID_CALIB_REPLY	0x206

#define CAN_MOTOR_CMD_DLC	6
#define CAN_ESTOP_DLC		2
#define CAN_GIMBAL_CMD_DLC	7
#define CAN_CALIB_CMD_DLC	8
#define CAN_STEER_TEST_DLC	4
#define CAN_STEER_CMD_DLC	4
#define CAN_CALIB_REPLY_DLC	8
#define CAN_CMD_VALID		(1u << 0)
// 0x102 byte0 command codes.
#define CAN_ESTOP_ENGAGE	0x01
#define CAN_ESTOP_RELEASE	0x02

// 0x205 byte7 estop_state values. The MCU also reports BOOT whenever a stop
// event is still pending in the ISR handoff, so a status frame can never
// advertise a releasable state that the newest stop has already invalidated.
#define CAN_ESTOP_STATE_BOOT		0u
#define CAN_ESTOP_STATE_ENGAGED		1u
#define CAN_ESTOP_STATE_RELEASED	2u

// Post-reset session handshake. Until an ENGAGE carrying this token is
// observed the MCU stays in BOOT and refuses every release, so neither a
// release frame queued before the reset nor an engage keepalive minted in a
// previous session can clear the boot latch. The host must re-arm explicitly
// (and re-authorize the release) after it observes estop_state == BOOT.
#define CAN_ESTOP_BOOT_TOKEN	0u

// Depth of the ISR -> task engage handoff. Any engage frame latches the stop;
// the tokens let the task tell a retry of the current transaction from a new
// one without a new stop being able to overwrite a late duplicate.
#define CAN_ESTOP_TOKEN_QUEUE	4u

// 0x205 flags. Battery-valid remains clear until a proven battery source exists.
#define SYS_FLAG_ESTOP		(1u << 0)
#define SYS_FLAG_FAULT		(1u << 1)
#define SYS_FLAG_IMU_READY	(1u << 2)
#define SYS_FLAG_BATTERY_VALID	(1u << 3)
#define SYS_FLAG_CMD_TIMEOUT	(1u << 4)

// A quiet stream can restart its sequence after this interval; motion must
// first resynchronize with a zero command. The host sends at 100 Hz.
#define CAN_COMMAND_TIMEOUT_MS	250u
#define CAN_GIMBAL_RESYNC_MS	500u
// 0x102 engages repeat at 100 Hz; a stop survives a much longer loss of the
// engage stream than a velocity command does, so the MCU only reports the
// stream as lost after this interval (status keeps latched either way).
#define CAN_ESTOP_TIMEOUT_MS	1000u
#define CAN_FAULT_INIT		1u
#define CAN_FAULT_RX_OVERFLOW	2u

// ---------------------------------------------------------------------------
// RX ring buffer — decouples ISR from main loop
// Depth must outpace worst-case interrupt burst (3 frames × 200Hz burst = 600
// frames/sec, main loop drains at ~1000 Hz → 64 is generous).
// ---------------------------------------------------------------------------
#define CAN_RX_RINGBUF_SIZE	64

typedef struct {
	CAN_RxHeaderTypeDef	header;
	uint8_t			data[8];
	uint32_t		received_ms;
} CanRxFrame;

typedef struct {
	CanRxFrame		buf[CAN_RX_RINGBUF_SIZE];
	volatile uint32_t	head;	// ISR writes
	volatile uint32_t	tail;	// main loop reads; volatile across ISR/task boundary
} CanRingBuf;

// ---------------------------------------------------------------------------
// Public API
// ---------------------------------------------------------------------------

// Helper: pack int16 into buf (little-endian)
static inline void put_i16(uint8_t *buf, int16_t v)
	{ buf[0] = (uint8_t)v; buf[1] = (uint8_t)(v >> 8); }

// One-time initialisation: start CAN peripheral, config filter, activate
// interrupt notification. Must be called after MX_CAN1_Init() and before
// any TX/RX.
// Returns 0 after peripheral/filter/notification setup succeeds; otherwise nonzero and E-stop remains latched.
int can_protocol_init(void);
int can_protocol_start_rx(void);

// Send one CAN frame (non-blocking). Returns 0 on success, -1 if all
// mailboxes full (frame dropped). Clears completed mailboxes first.
int  can_send_frame(uint32_t std_id, const uint8_t *data, uint8_t dlc);

// Decode queued frames; only accepts valid 0x101/0x102/0x103 payloads.
void can_command_process(void);
// Periodic call from existing command task; times out a previously-active
// velocity command and requests a safe ramp-down. It never changes the gimbal.
void can_command_watchdog_process(void);
uint8_t can_estop_is_active(void);
uint8_t can_command_timed_out(void);

// Interrupt callback — enqueues received frame into ring buffer.
// Called by HAL_CAN_IRQHandler() from CAN1_RX0_IRQHandler context.
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan);

// Ring buffer helpers (also exposed for debug/diagnostic)
int  can_ringbuf_is_empty(void);
int  can_ringbuf_is_full(void);

// Send protocol status frame 0x205 (flags, fault, unavailable battery, seq).
int  can_send_sys_status(void);

// Send calibration reply frame 0x206 (result, opcode, param/axis, seq, int32
// value). `value` is the raw parameter, applied pulse us, or 0 for ack-only ops.
int  can_send_calib_reply(uint8_t result, uint8_t opcode, uint8_t param,
			  uint8_t seq, int32_t value);

/* True when the last accepted 0x101 command was zero velocity and zero yaw
 * rate (or no command has been accepted since reset). Used by calib_idle_safe. */
uint8_t can_last_motion_was_zero(void);

/* Pause CAN RX around a flash erase and drain stale frames on resume. */
void can_rx_pause(void);
void can_rx_resume(void);

// Build system status flags for 0x205
uint8_t can_get_status_flags(void);
uint8_t can_get_fault_code(void);

#ifdef __cplusplus
}
#endif

#endif /* __CAN_PROTOCOL_H__ */
