#ifndef __GIMBAL_H__
#define __GIMBAL_H__

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

// 两自由度云台：Pan = SERVO3/PC8，Tilt = SERVO2/PA12
#define GIMBAL_PAN_MAX_DEG      40.0f
#define GIMBAL_TILT_MAX_DEG     25.0f
#define GIMBAL_CENTER_MS        300

typedef struct {
	float pan_deg;		// 当前水平角
	float tilt_deg;		// 当前俯仰角
	float pan_target_deg;
	float tilt_target_deg;
	float pan_max_deg;
	float tilt_max_deg;
	float pan_us_per_deg;
	float tilt_us_per_deg;
	uint16_t pan_center_us;
	uint16_t tilt_center_us;
	uint8_t enabled;
} Gimbal;

void gimbal_init(void);
/* Rebuild pan/tilt conversion from the current calibration table (called on
 * boot after calib_init and whenever a calibration parameter changes). */
void gimbal_apply_calib(void);
void gimbal_set_angle(float pan_deg, float tilt_deg, uint32_t move_ms);
void gimbal_move_by(float d_pan_deg, float d_tilt_deg, uint32_t move_ms);
void gimbal_center(uint32_t move_ms);
void gimbal_set_enabled(uint8_t en);
const Gimbal *gimbal_get(void); // legacy pointer; snapshot only
uint8_t gimbal_is_enabled(void);
void gimbal_update(void);

#ifdef __cplusplus
}
#endif

#endif /* __GIMBAL_H__ */
