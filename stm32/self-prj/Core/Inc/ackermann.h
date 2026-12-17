#ifndef __ACKERMANN_H__
#define __ACKERMANN_H__

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

// 阿克曼底盘：后轮双电机差速 + 前轮转向舵机 SERVO4/PC9
#define ACKERMANN_WHEELBASE_MM      218.0f
#define ACKERMANN_TRACK_MM          195.0f
#define ACKERMANN_WHEEL_DIAMETER_MM 65.0f
#define ACKERMANN_WHEEL_CIRC_MM     (3.14159265f * ACKERMANN_WHEEL_DIAMETER_MM)
#define ACKERMANN_STEER_MAX_DEG     25.0f
#define ACKERMANN_STEER_MAX_RAD     (ACKERMANN_STEER_MAX_DEG * 0.0174532925f)
#define ACKERMANN_V_MIN_MMS         20.0f
#define ACKERMANN_OMEGA_MAX         2.0f

typedef struct {
	float wheelbase_mm;
	float track_mm;
	float wheel_circ_mm;
	float steer_max_rad;
	float steer_max_deg;
	float steer_us_per_deg;
	int   steer_center_us;
	int   steer_pulse_us;

	float v_mms;
	float omega_rads;
	float steer_rad;
	uint8_t enabled;
} Ackermann;

void ackermann_init(void);
/* Rebuild steering conversion from the current calibration table. */
void ackermann_apply_calib(void);
void ackermann_set_cmd(float v_mms, float omega_rads);
void ackermann_set_steer(float steer_rad);
/* Stop both drive wheels and zero v/omega while keeping the current steering
 * angle. Used by the E-stop latch: E-stop stops propulsion but steering and
 * the camera gimbal stay controllable. */
void ackermann_stop_drive(void);
void ackermann_stop(void);
void ackermann_set_enabled(uint8_t en);
const Ackermann *ackermann_get(void);
void ackermann_update(void);
void ackermann_mutex_init(void);
void ackermann_copy_state(Ackermann *out);

#ifdef __cplusplus
}
#endif

#endif /* __ACKERMANN_H__ */
