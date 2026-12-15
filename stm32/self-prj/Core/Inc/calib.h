#ifndef __CALIB_H__
#define __CALIB_H__

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/* Runtime robot calibration shared by the MCU control path and the host.
 * Values are stored in flash (sector 7, 0x08060000) and can be updated over
 * CAN 0x104 without rebuilding the firmware. Units are fixed-point so the
 * on-wire format and the flash record stay independent of float ABI:
 *   servo pulses  : microseconds
 *   us_per_deg    : signed microseconds per degree * 100
 *   angle limits  : degrees * 100 (signed)
 *   chassis sizes : millimetres * 100; gear ratio * 100; encoder lines integer */

#define CALIB_SERVO_COUNT	4u

/* Axis order matches SERVO_IDX_* in servo.h. */
enum {
	CALIB_AXIS_SERVO1 = 0,
	CALIB_AXIS_TILT   = 1,	/* SERVO2 / PA12 / gimbal pitch */
	CALIB_AXIS_PAN    = 2,	/* SERVO3 / PC8  / gimbal yaw */
	CALIB_AXIS_STEER  = 3,	/* SERVO4 / PC9  / front steering */
};

/* Parameter IDs on CAN 0x104 set/get and 0x206 reply. */
enum {
	CALIB_PARAM_TILT_CENTER_US = 1,
	CALIB_PARAM_TILT_MIN_US,
	CALIB_PARAM_TILT_MAX_US,
	CALIB_PARAM_TILT_US_PER_DEG_X100,
	CALIB_PARAM_TILT_MIN_DEG_X100,
	CALIB_PARAM_TILT_MAX_DEG_X100,
	CALIB_PARAM_PAN_CENTER_US,
	CALIB_PARAM_PAN_MIN_US,
	CALIB_PARAM_PAN_MAX_US,
	CALIB_PARAM_PAN_US_PER_DEG_X100,
	CALIB_PARAM_PAN_MIN_DEG_X100,
	CALIB_PARAM_PAN_MAX_DEG_X100,
	CALIB_PARAM_STEER_CENTER_US,
	CALIB_PARAM_STEER_MIN_US,
	CALIB_PARAM_STEER_MAX_US,
	CALIB_PARAM_STEER_US_PER_DEG_X100,
	CALIB_PARAM_STEER_MIN_DEG_X100,
	CALIB_PARAM_STEER_MAX_DEG_X100,
	CALIB_PARAM_WHEEL_DIAMETER_MM_X100,
	CALIB_PARAM_GEAR_RATIO_X100,
	CALIB_PARAM_ENCODER_LINES,
	CALIB_PARAM_WHEELBASE_MM_X100,
	CALIB_PARAM_TRACK_WIDTH_MM_X100,
	CALIB_PARAM_COUNT
};

/* 0x104 opcodes. */
enum {
	CALIB_OP_SET = 1,
	CALIB_OP_GET = 2,
	CALIB_OP_SAVE = 3,
	CALIB_OP_DEFAULTS = 4,
	CALIB_OP_RAW_SERVO = 5,
	CALIB_OP_SESSION = 6,
	CALIB_OP_END = 7,
	CALIB_OP_STEER_TEST = 8,	/* used on 0x105 and echoed on 0x206 */
};

/* 0x206 result codes. */
enum {
	CALIB_RESULT_OK = 0,
	CALIB_RESULT_UNKNOWN_PARAM = 1,
	CALIB_RESULT_INVALID_VALUE = 2,
	CALIB_RESULT_FLASH_ERROR = 3,
	CALIB_RESULT_REJECTED_MOVING = 4,
	CALIB_RESULT_BAD_FRAME = 5,
	CALIB_RESULT_NOT_ACTIVE = 6,
};

typedef struct {
	uint16_t center_us;
	uint16_t min_us;
	uint16_t max_us;
	int16_t  us_per_deg_x100;
	int16_t  min_deg_x100;
	int16_t  max_deg_x100;
} CalibServoAxis;

typedef struct {
	CalibServoAxis servo[CALIB_SERVO_COUNT];
	uint32_t wheel_diameter_x100;
	uint32_t gear_ratio_x100;
	uint16_t encoder_lines;
	uint16_t reserved;
	uint32_t wheelbase_x100;
	uint32_t track_width_x100;
} CalibConfig;

/* Load defaults, then a valid record from flash if present. Call before
 * servo_init/gimbal_init/ackermann_init. */
void calib_init(void);

const CalibConfig *calib_get(void);

/* Validate and apply one parameter. Returns a CALIB_RESULT_* code. */
uint8_t calib_set_param(uint16_t param_id, int32_t value, int32_t *applied);
uint8_t calib_get_param(uint16_t param_id, int32_t *value);

/* Persist the current config to flash sector 7 (pauses servo outputs). */
uint8_t calib_save(void);
uint32_t calib_flash_diag(void);
uint8_t calib_restore_defaults(void);

/* Push the current config into gimbal/ackermann coefficients. Servo limits and
 * encoder scaling read calib_get() directly. */
void calib_apply_all(void);

/* True when the MCU considers it safe to apply calibration outside a session:
 * wheel speed < 20 mm/s and (E-stop active, velocity command silent/timed out,
 * or the last accepted command was zero). */
uint8_t calib_idle_safe(void);

/* Calibration session (hostc holds wheels braked and blocks motion commands). */
uint8_t calib_session_active(void);
void calib_session_keepalive(void);
void calib_session_end(void);
/* Call periodically from the command task; expires the session after 800 ms
 * without session/raw/steer activity. */
void calib_session_task(void);

/* Raw pulse test inside an active session. Axis is CALIB_AXIS_TILT/PAN/STEER.
 * Accepted range is axis min_us-60 .. max_us+60 clipped to 500..2500. */
uint8_t calib_raw_servo(uint8_t axis, uint16_t us, uint16_t *applied);

/* Steer angle test inside an active session (degrees * 100). */
uint8_t calib_steer_test(int16_t deg_x100, uint16_t *applied_pulse);

#ifdef __cplusplus
}
#endif

#endif /* __CALIB_H__ */
