#include "calib.h"
#include "servo.h"
#include "gimbal.h"
#include "ackermann.h"
#include "motor.h"
#include "can_protocol.h"
#include "stm32f4xx_hal.h"
#include "stm32f4xx_hal_flash.h"
#include "rtt_debug.h"
#include "FreeRTOS.h"
#include "task.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

#define CALIB_FLASH_ADDR	0x08060000u
#define CALIB_FLASH_MAGIC	0x43414C31u	/* "CAL1" */
#define CALIB_FLASH_VERSION	1u
#define CALIB_SESSION_TIMEOUT_MS	800u

typedef struct {
	uint32_t magic;
	uint16_t version;
	uint16_t length;
	CalibConfig cfg;
	uint32_t crc;
} CalibRecord;

typedef char calib_record_multiple_of_8[(sizeof(CalibRecord) % 8u) == 0u ? 1 : -1];
typedef char calib_config_natural[(offsetof(CalibRecord, cfg) % 4u) == 0u ? 1 : -1];

static CalibConfig s_cfg;
static uint8_t s_session_active;
static uint32_t s_session_activity_ms;
static uint8_t s_loaded_from_flash;
/* Diagnostic bits for a failed SAVE, returned in the 0x206 value field:
 * bits0-3 unlock/erase/program/memcmp stage, bits4-7 program index,
 * bits8-15 FLASH->SR snapshot, bits16-31 sector_error. */
static uint32_t s_flash_diag;

static void center_actuators(void);
static void apply_axis_after_set(uint16_t param_id);

static const CalibConfig k_defaults = {
	.servo = {
		[CALIB_AXIS_SERVO1] = { 1500, 500, 2500, 0, 0, 0 },
		[CALIB_AXIS_TILT]   = { 1455, 940, 1970, 2060, -2500, 2500 },
		[CALIB_AXIS_PAN]    = { 1400, 700, 2100, 1750, -4000, 4000 },
		[CALIB_AXIS_STEER]  = { 1435, 660, 2210, 3100, -2500, 2500 },
	},
	.wheel_diameter_x100 = 6500,
	.gear_ratio_x100 = 3000,
	.encoder_lines = 13,
	.reserved = 0,
	.wheelbase_x100 = 21800,
	.track_width_x100 = 19500,
};

static uint32_t crc32_bytes(const uint8_t *data, uint32_t length)
{
	uint32_t crc = 0xFFFFFFFFu;
	for (uint32_t i = 0; i < length; i++) {
		crc ^= data[i];
		for (uint8_t b = 0; b < 8u; b++)
			crc = (crc & 1u) ? ((crc >> 1) ^ 0xEDB88320u) : (crc >> 1);
	}
	return ~crc;
}

static int32_t abs_i32(int32_t v) { return v < 0 ? -v : v; }

static uint8_t validate_axis(const CalibServoAxis *a)
{
	if (a->min_us < 500u || a->max_us > 2500u || a->min_us >= a->max_us)
		return 0;
	if (a->center_us < a->min_us + 20u || a->center_us > a->max_us - 20u)
		return 0;
	const int32_t usp = a->us_per_deg_x100;
	const int32_t absusp = abs_i32(usp);
	if (absusp < 500 || absusp > 30000)
		return 0;
	if (a->min_deg_x100 < -9000 || a->min_deg_x100 > -100 ||
	    a->max_deg_x100 < 100 || a->max_deg_x100 > 9000)
		return 0;
	/* No cross-field consistency requirement: calibration edits one field at
	 * a time (center first, then slope, then limits). Outputs are always
	 * clamped to [min_us, max_us], and ackermann/gimbal recompute the actual
	 * angle from the clamped pulse, so a temporarily unreachable command limit
	 * is safe and never drives the servo past its mechanical limits. */
	return 1;
}

static uint8_t validate_config(const CalibConfig *c)
{
	for (uint8_t i = 1; i < CALIB_SERVO_COUNT; i++) {
		if (!validate_axis(&c->servo[i]))
			return 0;
	}
	if (c->wheel_diameter_x100 < 1000u || c->wheel_diameter_x100 > 50000u) return 0;
	if (c->gear_ratio_x100 < 100u || c->gear_ratio_x100 > 100000u) return 0;
	if (c->encoder_lines < 1u || c->encoder_lines > 1000u) return 0;
	if (c->wheelbase_x100 < 1000u || c->wheelbase_x100 > 200000u) return 0;
	if (c->track_width_x100 < 1000u || c->track_width_x100 > 200000u) return 0;
	return 1;
}

static void load_defaults(void)
{
	s_cfg = k_defaults;
}

void calib_init(void)
{
	load_defaults();
	s_loaded_from_flash = 0;
	CalibRecord rec;
	memcpy(&rec, (const void *)(uintptr_t)CALIB_FLASH_ADDR, sizeof(rec));
	if (rec.magic == CALIB_FLASH_MAGIC &&
	    rec.version == CALIB_FLASH_VERSION &&
	    rec.length == sizeof(CalibConfig)) {
		const uint32_t crc = crc32_bytes((const uint8_t *)&rec,
						 offsetof(CalibRecord, crc));
		if (crc == rec.crc && validate_config(&rec.cfg)) {
			s_cfg = rec.cfg;
			s_loaded_from_flash = 1;
		}
	}
	RTT_INF("CALIB: loaded %s (steer center=%u us, wheel=%lu.%02lu mm)\n",
		s_loaded_from_flash ? "flash" : "defaults",
		(unsigned)s_cfg.servo[CALIB_AXIS_STEER].center_us,
		(unsigned long)(s_cfg.wheel_diameter_x100 / 100u),
		(unsigned long)(s_cfg.wheel_diameter_x100 % 100u));
}

const CalibConfig *calib_get(void) { return &s_cfg; }

/* ---------------- parameter mapping ---------------- */

static CalibServoAxis *axis_for_param(uint16_t param_id, uint16_t *field)
{
	uint16_t idx;
	if (param_id >= CALIB_PARAM_TILT_CENTER_US && param_id <= CALIB_PARAM_TILT_MAX_DEG_X100) {
		idx = CALIB_AXIS_TILT;
		*field = (uint16_t)(param_id - CALIB_PARAM_TILT_CENTER_US);
	} else if (param_id >= CALIB_PARAM_PAN_CENTER_US && param_id <= CALIB_PARAM_PAN_MAX_DEG_X100) {
		idx = CALIB_AXIS_PAN;
		*field = (uint16_t)(param_id - CALIB_PARAM_PAN_CENTER_US);
	} else if (param_id >= CALIB_PARAM_STEER_CENTER_US && param_id <= CALIB_PARAM_STEER_MAX_DEG_X100) {
		idx = CALIB_AXIS_STEER;
		*field = (uint16_t)(param_id - CALIB_PARAM_STEER_CENTER_US);
	} else {
		return NULL;
	}
	return &s_cfg.servo[idx];
}

uint8_t calib_get_param(uint16_t param_id, int32_t *value)
{
	if (value == NULL) return CALIB_RESULT_BAD_FRAME;
	uint16_t field = 0;
	CalibServoAxis *a = axis_for_param(param_id, &field);
	if (a != NULL) {
		switch (field) {
		case 0: *value = a->center_us; return CALIB_RESULT_OK;
		case 1: *value = a->min_us; return CALIB_RESULT_OK;
		case 2: *value = a->max_us; return CALIB_RESULT_OK;
		case 3: *value = a->us_per_deg_x100; return CALIB_RESULT_OK;
		case 4: *value = a->min_deg_x100; return CALIB_RESULT_OK;
		case 5: *value = a->max_deg_x100; return CALIB_RESULT_OK;
		default: return CALIB_RESULT_UNKNOWN_PARAM;
		}
	}
	switch (param_id) {
	case CALIB_PARAM_WHEEL_DIAMETER_MM_X100: *value = (int32_t)s_cfg.wheel_diameter_x100; return CALIB_RESULT_OK;
	case CALIB_PARAM_GEAR_RATIO_X100: *value = (int32_t)s_cfg.gear_ratio_x100; return CALIB_RESULT_OK;
	case CALIB_PARAM_ENCODER_LINES: *value = (int32_t)s_cfg.encoder_lines; return CALIB_RESULT_OK;
	case CALIB_PARAM_WHEELBASE_MM_X100: *value = (int32_t)s_cfg.wheelbase_x100; return CALIB_RESULT_OK;
	case CALIB_PARAM_TRACK_WIDTH_MM_X100: *value = (int32_t)s_cfg.track_width_x100; return CALIB_RESULT_OK;
	default: return CALIB_RESULT_UNKNOWN_PARAM;
	}
}

uint8_t calib_set_param(uint16_t param_id, int32_t value, int32_t *applied)
{
	CalibConfig candidate = s_cfg;
	uint16_t field = 0;
	CalibServoAxis *src = axis_for_param(param_id, &field);
	if (src != NULL) {
		uint16_t idx = (uint16_t)(src - s_cfg.servo);
		CalibServoAxis *a = &candidate.servo[idx];
		switch (field) {
		case 0: if (value < 0 || value > 65535) return CALIB_RESULT_INVALID_VALUE; a->center_us = (uint16_t)value; break;
		case 1: if (value < 0 || value > 65535) return CALIB_RESULT_INVALID_VALUE; a->min_us = (uint16_t)value; break;
		case 2: if (value < 0 || value > 65535) return CALIB_RESULT_INVALID_VALUE; a->max_us = (uint16_t)value; break;
		case 3: if (value < -32768 || value > 32767) return CALIB_RESULT_INVALID_VALUE; a->us_per_deg_x100 = (int16_t)value; break;
		case 4: if (value < -32768 || value > 32767) return CALIB_RESULT_INVALID_VALUE; a->min_deg_x100 = (int16_t)value; break;
		case 5: if (value < -32768 || value > 32767) return CALIB_RESULT_INVALID_VALUE; a->max_deg_x100 = (int16_t)value; break;
		default: return CALIB_RESULT_UNKNOWN_PARAM;
		}
	} else {
		switch (param_id) {
		case CALIB_PARAM_WHEEL_DIAMETER_MM_X100:
			if (value < 0) return CALIB_RESULT_INVALID_VALUE;
			candidate.wheel_diameter_x100 = (uint32_t)value; break;
		case CALIB_PARAM_GEAR_RATIO_X100:
			if (value < 0) return CALIB_RESULT_INVALID_VALUE;
			candidate.gear_ratio_x100 = (uint32_t)value; break;
		case CALIB_PARAM_ENCODER_LINES:
			if (value < 0 || value > 65535) return CALIB_RESULT_INVALID_VALUE;
			candidate.encoder_lines = (uint16_t)value; break;
		case CALIB_PARAM_WHEELBASE_MM_X100:
			if (value < 0) return CALIB_RESULT_INVALID_VALUE;
			candidate.wheelbase_x100 = (uint32_t)value; break;
		case CALIB_PARAM_TRACK_WIDTH_MM_X100:
			if (value < 0) return CALIB_RESULT_INVALID_VALUE;
			candidate.track_width_x100 = (uint32_t)value; break;
		default:
			return CALIB_RESULT_UNKNOWN_PARAM;
		}
	}
	if (!validate_config(&candidate))
		return CALIB_RESULT_INVALID_VALUE;
	/* The encoder/servo tasks read s_cfg concurrently. A 68-byte struct
	 * assignment is not atomic, so publish the validated candidate inside a
	 * FreeRTOS critical section (no context switch, no ISR) to keep every
	 * reader on either the old or the new table, never a mixed one. */
	taskENTER_CRITICAL();
	s_cfg = candidate;
	taskEXIT_CRITICAL();
	calib_apply_all();
	apply_axis_after_set(param_id);
	if (applied != NULL) (void)calib_get_param(param_id, applied);
	return CALIB_RESULT_OK;
}

void calib_apply_all(void)
{
	gimbal_apply_calib();
	ackermann_apply_calib();
}

/* ---------------- flash persistence ---------------- */

static void flash_clear_error_flags(void)
{
	__HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_EOP | FLASH_FLAG_OPERR | FLASH_FLAG_WRPERR |
			       FLASH_FLAG_PGAERR | FLASH_FLAG_PGPERR | FLASH_FLAG_PGSERR);
}

static uint8_t flash_program_record(const CalibRecord *rec)
{
	s_flash_diag = 0;
	HAL_StatusTypeDef hs = HAL_FLASH_Unlock();
	flash_clear_error_flags();
	if (hs != HAL_OK) s_flash_diag |= 1u;
	FLASH_EraseInitTypeDef erase;
	memset(&erase, 0, sizeof(erase));
	erase.TypeErase = FLASH_TYPEERASE_SECTORS;
	erase.Sector = FLASH_SECTOR_7;
	erase.NbSectors = 1;
	erase.VoltageRange = FLASH_VOLTAGE_RANGE_3;
	uint32_t sector_error = 0;
	HAL_StatusTypeDef he = HAL_FLASHEx_Erase(&erase, &sector_error);
	RTT_INF("CALIB: flash unlock=%d erase=%d sector_err=%lu sr=0x%08lX cr=0x%08lX\n",
		(int)hs, (int)he, (unsigned long)sector_error,
		(unsigned long)FLASH->SR, (unsigned long)FLASH->CR);
	if (he != HAL_OK) {
		s_flash_diag |= 2u | ((sector_error & 0xFFu) << 16) |
			((uint32_t)(FLASH->SR & 0xFFu) << 8);
		HAL_FLASH_Lock();
		return CALIB_RESULT_FLASH_ERROR;
	}
	const uint8_t *bytes = (const uint8_t *)rec;
	const uint32_t words = (uint32_t)sizeof(CalibRecord) / 4u;
	for (uint32_t i = 0; i < words; i++) {
		uint32_t word;
		memcpy(&word, &bytes[i * 4u], sizeof(word));
		/* Word (32-bit) programming: each write is one flash sequence, so a
		 * pending FreeRTOS/CAN/TIM interrupt between words cannot break a
		 * double-word sequence (PGS/PGA). Mask interrupts around the call
		 * anyway; it completes in microseconds. */
		const uint32_t primask = __get_PRIMASK();
		__disable_irq();
		HAL_StatusTypeDef hp = HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD,
				      CALIB_FLASH_ADDR + i * 4u, word);
		if (!primask) __enable_irq();
		if (hp != HAL_OK) {
			s_flash_diag |= 4u | ((i & 0xFu) << 4) |
				((uint32_t)(FLASH->SR & 0xFFu) << 8);
			RTT_INF("CALIB: flash program i=%lu rc=%d sr=0x%08lX cr=0x%08lX\n",
				(unsigned long)i, (int)hp,
				(unsigned long)FLASH->SR, (unsigned long)FLASH->CR);
			HAL_FLASH_Lock();
			return CALIB_RESULT_FLASH_ERROR;
		}
	}
	RTT_INF("CALIB: flash program ok (%lu words) sr=0x%08lX\n",
		(unsigned long)words, (unsigned long)FLASH->SR);
	HAL_FLASH_Lock();
	/* The flash data cache may still hold the pre-erase 0xFFFFFFFF lines that
	 * calib_init() read; reset it before verifying the programmed record. */
	__HAL_FLASH_DATA_CACHE_DISABLE();
	__HAL_FLASH_DATA_CACHE_RESET();
	__HAL_FLASH_DATA_CACHE_ENABLE();
	if (memcmp((const void *)(uintptr_t)CALIB_FLASH_ADDR, rec, sizeof(CalibRecord)) != 0) {
		s_flash_diag |= 8u;
		return CALIB_RESULT_FLASH_ERROR;
	}
	return CALIB_RESULT_OK;
}

uint8_t calib_save(void)
{
	CalibRecord rec;
	memset(&rec, 0, sizeof(rec));
	rec.magic = CALIB_FLASH_MAGIC;
	rec.version = CALIB_FLASH_VERSION;
	rec.length = (uint16_t)sizeof(CalibConfig);
	rec.cfg = s_cfg;
	rec.crc = crc32_bytes((const uint8_t *)&rec, offsetof(CalibRecord, crc));

	/* Servo interrupts cannot run for ~1-2 s during the sector erase. Force
	 * every pulse line low first so no channel is held at a 100% duty pulse. */
	servo_pause_outputs();
	can_rx_pause();
	/* Do not mask every interrupt: SysTick/HAL timeouts stay alive and only
	 * the servo scanner is paused by s_paused. Flash erase stalls the CPU for
	 * ~1-2 s on its own; commands arriving meanwhile are drained on resume. */
	uint8_t result = flash_program_record(&rec);
	can_rx_resume();
	servo_resume_outputs();
	if (calib_session_active())
		s_session_activity_ms = HAL_GetTick();
	RTT_INF("CALIB: save diag=0x%08lX\n", (unsigned long)s_flash_diag);
	if (result == CALIB_RESULT_OK) {
		s_loaded_from_flash = 1;
		RTT_INF("CALIB: saved to flash, crc=0x%08lX bytes=%u\n",
			(unsigned long)rec.crc, (unsigned)sizeof(rec));
	}
	return result;
}

uint32_t calib_flash_diag(void) { return s_flash_diag; }

uint8_t calib_restore_defaults(void)
{
	taskENTER_CRITICAL();
	load_defaults();
	taskEXIT_CRITICAL();
	servo_clear_all_raw();
	calib_apply_all();
	center_actuators();
	return CALIB_RESULT_OK;
}

static void center_actuators(void)
{
	const CalibConfig *c = calib_get();
	servo_clear_all_raw();
	ackermann_stop();
	servo_set_pulse_us(SERVO_IDX_GIMBAL_PAN, c->servo[CALIB_AXIS_PAN].center_us);
	servo_set_pulse_us(SERVO_IDX_GIMBAL_PITCH, c->servo[CALIB_AXIS_TILT].center_us);
}

/* Make a freshly stored table visible immediately in the physical outputs.
 * A SET inside a session releases only the changed axis' raw test pulse and
 * drives that axis to its logical target (center), so editing center_us is
 * observable right away while the other axes' raw tests keep running. */
static void apply_axis_after_set(uint16_t param_id)
{
	const CalibConfig *c = calib_get();
	if (param_id >= CALIB_PARAM_TILT_CENTER_US && param_id <= CALIB_PARAM_TILT_MAX_DEG_X100) {
		servo_clear_raw(SERVO_IDX_GIMBAL_PITCH);
		if (!s_session_active) {
			const Gimbal *g = gimbal_get();
			if (g->enabled) {
				gimbal_set_angle(g->pan_target_deg, g->tilt_target_deg, 0);
				return;
			}
		}
		servo_set_pulse_us(SERVO_IDX_GIMBAL_PITCH, c->servo[CALIB_AXIS_TILT].center_us);
	} else if (param_id >= CALIB_PARAM_PAN_CENTER_US && param_id <= CALIB_PARAM_PAN_MAX_DEG_X100) {
		servo_clear_raw(SERVO_IDX_GIMBAL_PAN);
		if (!s_session_active) {
			const Gimbal *g = gimbal_get();
			if (g->enabled) {
				gimbal_set_angle(g->pan_target_deg, g->tilt_target_deg, 0);
				return;
			}
		}
		servo_set_pulse_us(SERVO_IDX_GIMBAL_PAN, c->servo[CALIB_AXIS_PAN].center_us);
	} else if (param_id >= CALIB_PARAM_STEER_CENTER_US &&
		   param_id <= CALIB_PARAM_STEER_MAX_DEG_X100) {
		servo_clear_raw(SERVO_IDX_STEERING);
		ackermann_stop();
	}
}

/* ---------------- calibration session ---------------- */

uint8_t calib_session_active(void) { return s_session_active; }

void calib_session_keepalive(void)
{
	const uint32_t now = HAL_GetTick();
	if (!s_session_active) {
		s_session_active = 1;
		motor_control_latch_estop();
		center_actuators();
		RTT_INF("CALIB: session start (wheels locked, steer/gimbal centered)\n");
	}
	s_session_activity_ms = now;
}

void calib_session_end(void)
{
	if (!s_session_active) return;
	s_session_active = 0;
	/* Force center pulses even if the gimbal had been disabled by the host:
	 * a raw test pulse must not be left holding the servo off-center when the
	 * session closes. */
	center_actuators();
	if (!can_estop_is_active())
		motor_control_release_estop();
	RTT_INF("CALIB: session end (centered, wheels braked)\n");
}

void calib_session_task(void)
{
	if (s_session_active &&
	    (uint32_t)(HAL_GetTick() - s_session_activity_ms) >= CALIB_SESSION_TIMEOUT_MS)
		calib_session_end();
}

uint8_t calib_idle_safe(void)
{
	Motor right, left;
	motor_control_copy_state(MOTOR_M1_RB, &right);
	motor_control_copy_state(MOTOR_M2_LB, &left);
	if (right.actual_speed > 20 || right.actual_speed < -20 ||
	    left.actual_speed > 20 || left.actual_speed < -20)
		return 0;
	if (can_estop_is_active() || can_command_timed_out())
		return 1;
	return can_last_motion_was_zero();
}

uint8_t calib_raw_servo(uint8_t axis, uint16_t us, uint16_t *applied)
{
	if (axis < CALIB_AXIS_TILT || axis > CALIB_AXIS_STEER)
		return CALIB_RESULT_BAD_FRAME;
	if (!s_session_active)
		return CALIB_RESULT_NOT_ACTIVE;
	const CalibServoAxis *a = &s_cfg.servo[axis];
	uint16_t lo = (uint16_t)((a->min_us > 560u) ? a->min_us - 60u : 500u);
	uint16_t hi = (uint16_t)((a->max_us < 2440u) ? a->max_us + 60u : 2500u);
	if (lo < 500u) lo = 500u;
	if (hi > 2500u) hi = 2500u;
	if (us < lo || us > hi)
		return CALIB_RESULT_INVALID_VALUE;
	servo_set_raw_us(axis, us);
	s_session_activity_ms = HAL_GetTick();
	if (applied != NULL) *applied = us;
	return CALIB_RESULT_OK;
}

uint8_t calib_steer_test(int16_t deg_x100, uint16_t *applied_pulse)
{
	if (!s_session_active)
		return CALIB_RESULT_NOT_ACTIVE;
	const CalibServoAxis *a = &s_cfg.servo[CALIB_AXIS_STEER];
	if (deg_x100 < a->min_deg_x100 || deg_x100 > a->max_deg_x100)
		return CALIB_RESULT_INVALID_VALUE;
	const int64_t scaled = (int64_t)deg_x100 * (int64_t)a->us_per_deg_x100;
	int32_t delta = (int32_t)((scaled >= 0 ? scaled + 5000 : scaled - 5000) / 10000);
	int32_t pulse = (int32_t)a->center_us + delta;
	if (pulse < (int32_t)a->min_us) pulse = a->min_us;
	if (pulse > (int32_t)a->max_us) pulse = a->max_us;
	servo_set_raw_us(CALIB_AXIS_STEER, (uint16_t)pulse);
	s_session_activity_ms = HAL_GetTick();
	if (applied_pulse != NULL) *applied_pulse = (uint16_t)pulse;
	return CALIB_RESULT_OK;
}
