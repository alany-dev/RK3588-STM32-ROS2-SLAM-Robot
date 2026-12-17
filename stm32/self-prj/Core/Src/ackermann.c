#include "ackermann.h"
#include "servo.h"
#include "calib.h"
#include "motor.h"
#include <math.h>
#include <string.h>

static Ackermann s_ack;

static float clampf(float v, float lo, float hi)
{
	return v < lo ? lo : (v > hi ? hi : v);
}

static int steer_to_pulse(float steer_rad)
{
	const CalibServoAxis *sa = &calib_get()->servo[CALIB_AXIS_STEER];
	float deg = steer_rad * 57.2957795f;
	deg = clampf(deg, (float)sa->min_deg_x100 / 100.0f,
		     (float)sa->max_deg_x100 / 100.0f);

	int pulse = (int)((float)s_ack.steer_center_us
			  + deg * s_ack.steer_us_per_deg + (deg >= 0.0f ? 0.5f : -0.5f));
	if (pulse < (int)sa->min_us) pulse = sa->min_us;
	if (pulse > (int)sa->max_us) pulse = sa->max_us;
	return pulse;
}

static void apply_wheel_speeds(float left, float right)
{
	if (left > 32767.0f) left = 32767.0f;
	if (left < -32768.0f) left = -32768.0f;
	if (right > 32767.0f) right = 32767.0f;
	if (right < -32768.0f) right = -32768.0f;

	motor_control_set_target(MOTOR_M2_LB, (int16_t)left);
	motor_control_set_target(MOTOR_M1_RB, (int16_t)right);
}

void ackermann_apply_calib(void)
{
	const CalibConfig *c = calib_get();
	s_ack.wheelbase_mm = (float)c->wheelbase_x100 / 100.0f;
	s_ack.track_mm = (float)c->track_width_x100 / 100.0f;
	s_ack.wheel_circ_mm = 3.14159265f * (float)c->wheel_diameter_x100 / 100.0f;
	const float min_deg = (float)c->servo[CALIB_AXIS_STEER].min_deg_x100 / 100.0f;
	const float max_deg = (float)c->servo[CALIB_AXIS_STEER].max_deg_x100 / 100.0f;
	s_ack.steer_max_deg = max_deg;
	s_ack.steer_max_rad = max_deg * 0.0174532925f;
	s_ack.steer_center_us = c->servo[CALIB_AXIS_STEER].center_us;
	s_ack.steer_us_per_deg = (float)c->servo[CALIB_AXIS_STEER].us_per_deg_x100 / 100.0f;
	/* Restore a target that is inside the new usable angle span (asymmetric). */
	s_ack.steer_rad = clampf(s_ack.steer_rad, min_deg * 0.0174532925f,
		max_deg * 0.0174532925f);
}

void ackermann_init(void)
{
	memset(&s_ack, 0, sizeof(s_ack));
	ackermann_apply_calib();
	s_ack.steer_pulse_us = s_ack.steer_center_us;
	s_ack.enabled = 1;

	servo_set_pulse_us(SERVO_IDX_STEERING, s_ack.steer_pulse_us);
}

void ackermann_stop(void)
{
	s_ack.v_mms = 0.0f;
	s_ack.omega_rads = 0.0f;
	s_ack.steer_rad = 0.0f;
	s_ack.steer_pulse_us = s_ack.steer_center_us;
	apply_wheel_speeds(0.0f, 0.0f);
	servo_set_pulse_us(SERVO_IDX_STEERING, (uint16_t)s_ack.steer_pulse_us);
}

void ackermann_stop_drive(void)
{
	s_ack.v_mms = 0.0f;
	s_ack.omega_rads = 0.0f;
	apply_wheel_speeds(0.0f, 0.0f);
}

void ackermann_set_cmd(float v_mms, float omega_rads)
{
	if (!s_ack.enabled || !isfinite(v_mms) || !isfinite(omega_rads))
		return;
	if (calib_session_active())
		return;	/* calibration session owns steering and brakes */

	// 低速大角速度 = 原地转，单前轮阿克曼做不到，直接停车
	if (fabsf(v_mms) < ACKERMANN_V_MIN_MMS) {
		if (fabsf(omega_rads) > 0.2f) {
			ackermann_stop();
			return;
		}
		s_ack.v_mms = v_mms;
		s_ack.omega_rads = 0.0f;
		s_ack.steer_rad = 0.0f;
		s_ack.steer_pulse_us = s_ack.steer_center_us;
		apply_wheel_speeds(v_mms, v_mms);
		return;
	}

	if (omega_rads > ACKERMANN_OMEGA_MAX) omega_rads = ACKERMANN_OMEGA_MAX;
	if (omega_rads < -ACKERMANN_OMEGA_MAX) omega_rads = -ACKERMANN_OMEGA_MAX;

	// δ = atan(ωL / v)，再按舵机可达角度量化；用实际可达角重算 ω
	float delta = atanf(omega_rads * s_ack.wheelbase_mm / v_mms);
	{
		const CalibServoAxis *sa = &calib_get()->servo[CALIB_AXIS_STEER];
		delta = clampf(delta, (float)sa->min_deg_x100 / 100.0f * 0.0174532925f,
			       (float)sa->max_deg_x100 / 100.0f * 0.0174532925f);
	}

	int pulse = steer_to_pulse(delta);
	float actual_deg = ((float)pulse - (float)s_ack.steer_center_us)
			   / s_ack.steer_us_per_deg;
	float actual_delta = actual_deg * 0.0174532925f;

	omega_rads = v_mms * tanf(actual_delta) / s_ack.wheelbase_mm;

	// 角速度超限时 v 与 ω 等比例下降，保持曲率不变
	if (fabsf(omega_rads) > ACKERMANN_OMEGA_MAX) {
		float scale = ACKERMANN_OMEGA_MAX / fabsf(omega_rads);
		v_mms *= scale;
		omega_rads *= scale;
	}

	s_ack.v_mms = v_mms;
	s_ack.omega_rads = omega_rads;
	s_ack.steer_rad = actual_delta;
	s_ack.steer_pulse_us = pulse;

	float half_track = s_ack.track_mm * 0.5f;
	apply_wheel_speeds(v_mms - omega_rads * half_track,
			   v_mms + omega_rads * half_track);
}

void ackermann_set_steer(float steer_rad)
{
	if (!s_ack.enabled || !isfinite(steer_rad))
		return;
	if (calib_session_active())
		return;	/* use CAN 0x105 / raw pulses inside a session */

	{
		const CalibServoAxis *sa = &calib_get()->servo[CALIB_AXIS_STEER];
		float lo = (float)sa->min_deg_x100 / 100.0f * 0.0174532925f;
		float hi = (float)sa->max_deg_x100 / 100.0f * 0.0174532925f;
		steer_rad = clampf(steer_rad, lo, hi);
	}
	int pulse = steer_to_pulse(steer_rad);
	float actual_deg = ((float)pulse - (float)s_ack.steer_center_us)
			   / s_ack.steer_us_per_deg;
	float actual_delta = actual_deg * 0.0174532925f;

	s_ack.steer_rad = actual_delta;
	s_ack.steer_pulse_us = pulse;

	if (fabsf(s_ack.v_mms) >= ACKERMANN_V_MIN_MMS) {
		float omega = s_ack.v_mms * tanf(actual_delta) / s_ack.wheelbase_mm;
		if (fabsf(omega) > ACKERMANN_OMEGA_MAX) {
			float scale = ACKERMANN_OMEGA_MAX / fabsf(omega);
			s_ack.v_mms *= scale;
			omega *= scale;
		}
		s_ack.omega_rads = omega;
		float half_track = s_ack.track_mm * 0.5f;
		apply_wheel_speeds(s_ack.v_mms - omega * half_track,
				   s_ack.v_mms + omega * half_track);
	}
}

void ackermann_set_enabled(uint8_t en)
{
	if (en == 0) {
		ackermann_stop();
		s_ack.enabled = 0;
	} else {
		s_ack.enabled = 1;
	}
}

const Ackermann *ackermann_get(void)
{
	return &s_ack;
}

void ackermann_update(void)
{
	servo_set_pulse_us(SERVO_IDX_STEERING, (uint16_t)s_ack.steer_pulse_us);
}