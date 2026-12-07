#include "ackermann.h"
#include "motor.h"
#include "pwm_servo_porting.h"
#include "servo_param.h"
#include "console.h"
#include <math.h>
#include <string.h>

/* ==========================================================================
 * 阿克曼运动学实现
 *
 * 关键决策：原地转（v=0, ω≠0）必须拒绝。
 * 阿克曼几何下 v_L 与 v_R 会反向，但前轮只有一个转角，两个后轮无法绕
 * 同一点旋转 —— 强行执行会让车"拧"着走，轮胎侧滑、舵机堵转。
 * ========================================================================== */

static Ackermann s_ack;

/* 取用舵机对象（SERVO4 = 前轮转向） */
static PWMServoObjectTypeDef *steer_servo(void)
{
    return pwm_servos[SERVO_IDX_STEERING];
}

/* 转向角(rad) → 脉宽(µs)，并夹到 SERVO4 实测量程 */
static int steer_to_pulse(float steer_rad)
{
    float deg = steer_rad * 57.2957795f;
    float us  = (float)s_ack.steer_center_us + deg * s_ack.steer_us_per_deg;

    if (us > (float)SERVO4_PULSE_MAX) us = (float)SERVO4_PULSE_MAX;
    if (us < (float)SERVO4_PULSE_MIN) us = (float)SERVO4_PULSE_MIN;
    return (int)us;
}

/* 按 v_L / v_R 下发到两台后驱电机 */
static void apply_wheel_speeds(float v_l_mms, float v_r_mms)
{
    /* 注意电机编号：M1 = 右后（MOTOR_M1_RB），M2 = 左后（MOTOR_M2_LB） */
    if (v_l_mms >  32767.0f) v_l_mms =  32767.0f;
    if (v_l_mms < -32768.0f) v_l_mms = -32768.0f;
    if (v_r_mms >  32767.0f) v_r_mms =  32767.0f;
    if (v_r_mms < -32768.0f) v_r_mms = -32768.0f;

    motor_control_set_target(MOTOR_M2_LB, (int16_t)v_l_mms);
    motor_control_set_target(MOTOR_M1_RB, (int16_t)v_r_mms);
}

void ackermann_init(void)
{
    memset(&s_ack, 0, sizeof(s_ack));

    s_ack.wheelbase_mm    = ACKERMANN_WHEELBASE_MM;
    s_ack.track_mm        = ACKERMANN_TRACK_MM;
    s_ack.wheel_circ_mm   = ACKERMANN_WHEEL_CIRC_MM;
    s_ack.steer_max_rad   = ACKERMANN_STEER_MAX_RAD;
    s_ack.steer_us_per_deg = ACKERMANN_STEER_US_PER_DEG;
    s_ack.steer_center_us = ACKERMANN_STEER_CENTER_US;

    s_ack.v_mms       = 0.0f;
    s_ack.omega_rads  = 0.0f;
    s_ack.steer_rad   = 0.0f;
    s_ack.enabled     = 1u;

    /* 上电转向回中 */
    PWMServoObjectTypeDef *servo = steer_servo();
    if (servo != NULL) {
        pwm_servo_set_position(servo, (uint32_t)s_ack.steer_center_us, 200u);
    }
}

void ackermann_set_enabled(uint8_t en)
{
    s_ack.enabled = (en != 0u) ? 1u : 0u;
    if (!s_ack.enabled) {
        ackermann_stop();
    }
}

void ackermann_stop(void)
{
    s_ack.v_mms      = 0.0f;
    s_ack.omega_rads = 0.0f;
    s_ack.steer_rad  = 0.0f;

    apply_wheel_speeds(0.0f, 0.0f);

    PWMServoObjectTypeDef *servo = steer_servo();
    if (servo != NULL) {
        pwm_servo_set_position(servo, (uint32_t)s_ack.steer_center_us, 300u);
    }
}

void ackermann_set_cmd(float v_mms, float omega_rads)
{
    if (!s_ack.enabled) {
        return;
    }

    /* 角速度限幅 */
    if (omega_rads >  ACKERMANN_OMEGA_MAX) omega_rads =  ACKERMANN_OMEGA_MAX;
    if (omega_rads < -ACKERMANN_OMEGA_MAX) omega_rads = -ACKERMANN_OMEGA_MAX;

    /* 原地转：阿克曼做不到，拒绝并保持原状 */
    if (fabsf(v_mms) < ACKERMANN_V_MIN_MMS) {
        if (fabsf(omega_rads) > 1e-3f) {
            /* 低速 + 有角速度指令 → 只接受很小的转向，其余忽略 */
            if (fabsf(omega_rads) > 0.2f) {
                return;
            }
        }
        /* 低速直行：转角回中，两轮同速 */
        s_ack.v_mms      = v_mms;
        s_ack.omega_rads = omega_rads;
        s_ack.steer_rad  = 0.0f;
        apply_wheel_speeds(v_mms, v_mms);
        return;
    }

    /* 由 ω 反推前轮转角：δ = atan(ω·L / v) */
    float delta = atanf(omega_rads * s_ack.wheelbase_mm / v_mms);

    /* 超限：削 ω（保持 v），而不是削 v —— 削 v 会让实际航向与指令不符 */
    if (delta >  s_ack.steer_max_rad) {
        delta = s_ack.steer_max_rad;
        omega_rads = v_mms * tanf(delta) / s_ack.wheelbase_mm;
    } else if (delta < -s_ack.steer_max_rad) {
        delta = -s_ack.steer_max_rad;
        omega_rads = v_mms * tanf(delta) / s_ack.wheelbase_mm;
    }

    s_ack.v_mms      = v_mms;
    s_ack.omega_rads = omega_rads;
    s_ack.steer_rad  = delta;

    /* 左右后轮差速 */
    float half_track = s_ack.track_mm * 0.5f;
    float v_l = v_mms - omega_rads * half_track;
    float v_r = v_mms + omega_rads * half_track;

    apply_wheel_speeds(v_l, v_r);
}

void ackermann_set_steer(float steer_rad)
{
    if (!s_ack.enabled) {
        return;
    }

    if (steer_rad >  s_ack.steer_max_rad) steer_rad =  s_ack.steer_max_rad;
    if (steer_rad < -s_ack.steer_max_rad) steer_rad = -s_ack.steer_max_rad;

    s_ack.steer_rad = steer_rad;

    /* 用当前 v 反算 ω，再分配轮速 */
    if (fabsf(s_ack.v_mms) >= ACKERMANN_V_MIN_MMS) {
        float omega = s_ack.v_mms * tanf(steer_rad) / s_ack.wheelbase_mm;
        if (omega >  ACKERMANN_OMEGA_MAX) omega =  ACKERMANN_OMEGA_MAX;
        if (omega < -ACKERMANN_OMEGA_MAX) omega = -ACKERMANN_OMEGA_MAX;
        s_ack.omega_rads = omega;

        float half_track = s_ack.track_mm * 0.5f;
        apply_wheel_speeds(s_ack.v_mms - omega * half_track,
                           s_ack.v_mms + omega * half_track);
    }
}

const Ackermann *ackermann_get(void)
{
    return &s_ack;
}

void ackermann_update(void)
{
    PWMServoObjectTypeDef *servo = steer_servo();
    if (servo == NULL) {
        return;
    }

    int pulse = steer_to_pulse(s_ack.steer_rad);
    pwm_servo_set_position(servo, (uint32_t)pulse, 100u);
}