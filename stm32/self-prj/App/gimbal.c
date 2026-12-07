#include "gimbal.h"
#include "pwm_servo_porting.h"
#include "servo_param.h"
#include <string.h>

/* ==========================================================================
 * 云台位置伺服
 *
 * 两轴都是"角度 → 脉宽"的线性映射，中心点取量程中点（上电初始位）。
 * 缓动由 pwm_servo_duty_compare() 负责，本模块只管把目标角度换算成脉宽。
 * ========================================================================== */

static Gimbal s_gimbal;

static PWMServoObjectTypeDef *pan_servo(void)
{
    return pwm_servos[SERVO_IDX_GIMBAL_PAN];
}

static PWMServoObjectTypeDef *tilt_servo(void)
{
    return pwm_servos[SERVO_IDX_GIMBAL_PITCH];
}

/* 角度 → 脉宽，已限幅 */
static int pan_deg_to_us(float deg)
{
    float us = (float)SERVO3_PULSE_INIT + deg * GIMBAL_PAN_US_PER_DEG;
    if (us > (float)SERVO3_PULSE_MAX) us = (float)SERVO3_PULSE_MAX;
    if (us < (float)SERVO3_PULSE_MIN) us = (float)SERVO3_PULSE_MIN;
    return (int)us;
}

static int tilt_deg_to_us(float deg)
{
    float us = (float)SERVO2_PULSE_INIT + deg * GIMBAL_TILT_US_PER_DEG;
    if (us > (float)SERVO2_PULSE_MAX) us = (float)SERVO2_PULSE_MAX;
    if (us < (float)SERVO2_PULSE_MIN) us = (float)SERVO2_PULSE_MIN;
    return (int)us;
}

void gimbal_init(void)
{
    memset(&s_gimbal, 0, sizeof(s_gimbal));

    s_gimbal.pan_deg        = 0.0f;
    s_gimbal.tilt_deg       = 0.0f;
    s_gimbal.pan_target_deg = 0.0f;
    s_gimbal.tilt_target_deg = 0.0f;
    s_gimbal.move_ms        = GIMBAL_CENTER_MS;
    s_gimbal.enabled        = 1u;

    /* 上电回中（脉宽已在 pwm_servos_init() 里设成量程中点） */
    PWMServoObjectTypeDef *pan  = pan_servo();
    PWMServoObjectTypeDef *tilt = tilt_servo();

    if (pan != NULL) {
        pwm_servo_set_position(pan, (uint32_t)SERVO3_PULSE_INIT, GIMBAL_CENTER_MS);
    }
    if (tilt != NULL) {
        pwm_servo_set_position(tilt, (uint32_t)SERVO2_PULSE_INIT, GIMBAL_CENTER_MS);
    }
}

void gimbal_set_enabled(uint8_t en)
{
    s_gimbal.enabled = (en != 0u) ? 1u : 0u;
    if (!s_gimbal.enabled) {
        gimbal_center(GIMBAL_CENTER_MS);
    }
}

void gimbal_set_angle(float pan_deg, float tilt_deg, uint32_t move_ms)
{
    if (!s_gimbal.enabled) {
        return;
    }

    /* 限幅 */
    if (pan_deg >  GIMBAL_PAN_MAX_DEG) pan_deg =  GIMBAL_PAN_MAX_DEG;
    if (pan_deg < -GIMBAL_PAN_MAX_DEG) pan_deg = -GIMBAL_PAN_MAX_DEG;
    if (tilt_deg >  GIMBAL_TILT_MAX_DEG) tilt_deg =  GIMBAL_TILT_MAX_DEG;
    if (tilt_deg < -GIMBAL_TILT_MAX_DEG) tilt_deg = -GIMBAL_TILT_MAX_DEG;

    s_gimbal.pan_target_deg  = pan_deg;
    s_gimbal.tilt_target_deg = tilt_deg;
    s_gimbal.move_ms         = move_ms;

    PWMServoObjectTypeDef *pan  = pan_servo();
    PWMServoObjectTypeDef *tilt = tilt_servo();

    if (pan != NULL) {
        pwm_servo_set_position(pan, (uint32_t)pan_deg_to_us(pan_deg), move_ms);
    }
    if (tilt != NULL) {
        pwm_servo_set_position(tilt, (uint32_t)tilt_deg_to_us(tilt_deg), move_ms);
    }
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

const Gimbal *gimbal_get(void)
{
    return &s_gimbal;
}

void gimbal_update(void)
{
    /* 目标角度与脉宽的映射已在 gimbal_set_angle() 里完成，
     * 缓动由 TIM13 的 ISR 调 pwm_servo_duty_compare() 推进。
     * 这里只同步"当前角度"用于反馈。 */
    PWMServoObjectTypeDef *pan  = pan_servo();
    PWMServoObjectTypeDef *tilt = tilt_servo();

    if (pan != NULL) {
        s_gimbal.pan_deg = ((float)pan->duty_raw - (float)SERVO3_PULSE_INIT)
                         / GIMBAL_PAN_US_PER_DEG;
    }
    if (tilt != NULL) {
        s_gimbal.tilt_deg = ((float)tilt->duty_raw - (float)SERVO2_PULSE_INIT)
                          / GIMBAL_TILT_US_PER_DEG;
    }
}