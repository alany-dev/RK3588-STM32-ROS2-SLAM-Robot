#include "gimbal.h"
#include "servo.h"
#include "calib.h"
#include "FreeRTOS.h"
#include "task.h"
#include <math.h>
#include <string.h>

static Gimbal s_gimbal;
static void gimbal_lock(void) { taskENTER_CRITICAL(); }
static void gimbal_unlock(void) { taskEXIT_CRITICAL(); }

static float clampf(float v, float lo, float hi)
{
	return v < lo ? lo : (v > hi ? hi : v);
}

void gimbal_apply_calib(void)
{
	const CalibConfig *c = calib_get();
	/* Signed us/deg keeps the direction convention in one place: positive pan
	 * increases toward pan.max_deg, negative tilt toward tilt.min_deg. */
	s_gimbal.pan_center_us  = c->servo[CALIB_AXIS_PAN].center_us;
	s_gimbal.tilt_center_us = c->servo[CALIB_AXIS_TILT].center_us;
	s_gimbal.pan_us_per_deg  = (float)c->servo[CALIB_AXIS_PAN].us_per_deg_x100 / 100.0f;
	s_gimbal.tilt_us_per_deg = (float)c->servo[CALIB_AXIS_TILT].us_per_deg_x100 / 100.0f;
	const float pan_pos = (float)c->servo[CALIB_AXIS_PAN].max_deg_x100 / 100.0f;
	const float pan_neg = -(float)c->servo[CALIB_AXIS_PAN].min_deg_x100 / 100.0f;
	const float tilt_pos = (float)c->servo[CALIB_AXIS_TILT].max_deg_x100 / 100.0f;
	const float tilt_neg = -(float)c->servo[CALIB_AXIS_TILT].min_deg_x100 / 100.0f;
	s_gimbal.pan_max_deg  = (pan_pos > pan_neg) ? pan_pos : pan_neg;
	s_gimbal.tilt_max_deg = (tilt_pos > tilt_neg) ? tilt_pos : tilt_neg;
}

void gimbal_init(void)
{
	memset(&s_gimbal, 0, sizeof(s_gimbal));
	gimbal_apply_calib();
	s_gimbal.enabled = 1;

	servo_set_pulse_us(SERVO_IDX_GIMBAL_PAN,  s_gimbal.pan_center_us);
	servo_set_pulse_us(SERVO_IDX_GIMBAL_PITCH, s_gimbal.tilt_center_us);
}

void gimbal_set_angle(float pan_deg, float tilt_deg, uint32_t move_ms)
{
	(void)move_ms;	// 当前直接下发目标；缓动由上层命令节奏决定

	if (!isfinite(pan_deg) || !isfinite(tilt_deg))
		return;
	if (calib_session_active())
		return;	/* calibration session owns the gimbal */
	gimbal_lock();
	if (!s_gimbal.enabled) {
		gimbal_unlock();
		return;
	}

	{
		const CalibConfig *c = calib_get();
		pan_deg  = clampf(pan_deg, (float)c->servo[CALIB_AXIS_PAN].min_deg_x100 / 100.0f,
				 (float)c->servo[CALIB_AXIS_PAN].max_deg_x100 / 100.0f);
		tilt_deg = clampf(tilt_deg, (float)c->servo[CALIB_AXIS_TILT].min_deg_x100 / 100.0f,
				 (float)c->servo[CALIB_AXIS_TILT].max_deg_x100 / 100.0f);
	}

	s_gimbal.pan_target_deg  = pan_deg;
	s_gimbal.tilt_target_deg = tilt_deg;

	int pan_us  = (int)((float)s_gimbal.pan_center_us
			    + pan_deg * s_gimbal.pan_us_per_deg + (pan_deg >= 0.0f ? 0.5f : -0.5f));
	int tilt_us = (int)((float)s_gimbal.tilt_center_us
			    + tilt_deg * s_gimbal.tilt_us_per_deg + (tilt_deg >= 0.0f ? 0.5f : -0.5f));

	servo_set_pulse_us(SERVO_IDX_GIMBAL_PAN,  (uint16_t)pan_us);
	servo_set_pulse_us(SERVO_IDX_GIMBAL_PITCH, (uint16_t)tilt_us);
	gimbal_unlock();
}

void gimbal_move_by(float d_pan_deg, float d_tilt_deg, uint32_t move_ms)
{
	gimbal_set_angle(s_gimbal.pan_target_deg + d_pan_deg,
			 s_gimbal.tilt_target_deg + d_tilt_deg,
			 move_ms);
}

void gimbal_center(uint32_t move_ms)
{
	gimbal_set_angle(0.0f, 0.0f, move_ms);
}

void gimbal_set_enabled(uint8_t en)
{
	if (en == 0) {
		/* Disable first, then explicitly center and hold the safe target. */
		s_gimbal.enabled = 0;
		s_gimbal.pan_target_deg = 0.0f;
		s_gimbal.tilt_target_deg = 0.0f;
		s_gimbal.pan_deg = 0.0f;
		s_gimbal.tilt_deg = 0.0f;
		servo_set_pulse_us(SERVO_IDX_GIMBAL_PAN, s_gimbal.pan_center_us);
		servo_set_pulse_us(SERVO_IDX_GIMBAL_PITCH, s_gimbal.tilt_center_us);
	} else {
		s_gimbal.enabled = 1;
	}
}

const Gimbal *gimbal_get(void)
{
	return &s_gimbal;
}

uint8_t gimbal_is_enabled(void) { return s_gimbal.enabled; }

void gimbal_update(void)
{
	// 舵机层直接使用目标脉宽；这里只维护反馈角，供 OLED/调试读取
	s_gimbal.pan_deg  = s_gimbal.pan_target_deg;
	s_gimbal.tilt_deg = s_gimbal.tilt_target_deg;
}
