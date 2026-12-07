#ifndef __GIMBAL_H__
#define __GIMBAL_H__

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include "pwm_servo.h"

/* ==========================================================================
 * 两自由度 PWM 舵机云台（Pan/Tilt）
 *
 * 硬件
 * ----
 *   Pan （水平）→ SERVO3 / PC8，TIM13 第 2 时隙
 *   Tilt（俯仰）→ SERVO2 / PA12，TIM13 第 1 时隙
 *
 * 控制模型
 * --------
 * 位置伺服，直接复用 pwm_servo_set_position()：
 *   pulse = INIT + angle_deg × US_PER_DEG
 *
 * 与转向舵机的区别
 * ---------------
 *   转向：贴着机械极限标定，超一点就堵转
 *   云台：量程是**软件预留**的，可以放心用满，但也不能越界
 *
 * 角度约定
 * --------
 *   pan  ：0 = 正中，正 = 向左（从车头看）
 *   tilt ：0 = 水平，正 = 抬头
 *   两者都是相对量，上电回中位
 * ========================================================================== */

/** 上电/停止时的回中时长（ms） */
#define GIMBAL_CENTER_MS        300

/** 角度限幅（度）。由 SERVO2/SERVO3 量程反推，见 gimbal.c */
#define GIMBAL_PAN_MAX_DEG      40.0f
#define GIMBAL_TILT_MAX_DEG     25.0f

/** 转角 → 脉宽的灵敏度（µs/°） */
#define GIMBAL_PAN_US_PER_DEG   ((float)(SERVO3_PULSE_MAX - SERVO3_PULSE_MIN) \
                                 / (2.0f * GIMBAL_PAN_MAX_DEG))
#define GIMBAL_TILT_US_PER_DEG  ((float)(SERVO2_PULSE_MAX - SERVO2_PULSE_MIN) \
                                 / (2.0f * GIMBAL_TILT_MAX_DEG))

/* ---------------------------------------------------------------------------
 * 状态
 * ------------------------------------------------------------------------- */
typedef struct {
    float pan_deg;      /* 当前水平角（度），0 = 正中，正 = 左 */
    float tilt_deg;     /* 当前俯仰角（度），0 = 水平，正 = 抬 */

    float pan_target_deg;
    float tilt_target_deg;

    uint32_t move_ms;   /* 缓动时长 */
    uint8_t  enabled;
} Gimbal;

/* ---------------------------------------------------------------------------
 * 公共 API
 * ------------------------------------------------------------------------- */

/** 初始化：上电回中 */
void gimbal_init(void);

/** 设置目标角度（度），带缓动 */
void gimbal_set_angle(float pan_deg, float tilt_deg, uint32_t move_ms);

/** 相对移动（度） */
void gimbal_move_by(float d_pan_deg, float d_tilt_deg, uint32_t move_ms);

/** 回中 */
void gimbal_center(uint32_t move_ms);

/** 使能/失能（急停或云台收纳时） */
void gimbal_set_enabled(uint8_t en);

/** 取状态（只读） */
const Gimbal *gimbal_get(void);

/** 每 20ms 调用一次：把目标角度写入舵机 */
void gimbal_update(void);

#ifdef __cplusplus
}
#endif

#endif /* __GIMBAL_H__ */