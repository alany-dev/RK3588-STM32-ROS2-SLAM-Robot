#include "motor.h"
#include "main.h"
#include <stdlib.h>
#include <string.h>

/* ==========================================================================
 * 直流电机驱动（8870 双 PWM）
 *
 * 定时器分配（见 .ioc）：
 *   TIM1  CH1=PE9   CH2=PE11  CH3=PE13  CH4=PE14   全部 PWM1 模式，10 kHz
 *   TIM5  PA0/PA1   编码器（M1）
 *   TIM2  PA15/PB3  编码器（M2）
 * ========================================================================== */

/* 硬件映射表 —— 索引即 MotorID
 *
 * 注意 M1 的 IN1 在 CH4、IN2 在 CH3；M2 的 IN1 在 CH2、IN2 在 CH1。
 * 这不是笔误，是图纸上 8870 的 IN1/IN2 与 PE 引脚的对应关系：
 *   M1: U5  IN2=PE13(CH3)  IN1=PE14(CH4)
 *   M2: U10 IN2=PE9 (CH1)  IN1=PE11(CH2)
 * 所以 ch_a 一律填 IN1 对应的通道，ch_b 填 IN2 的。 */
static Motor g_motors[MOTOR_COUNT] = {
    [MOTOR_M1_RB] = {
        .id    = MOTOR_M1_RB,
        .htim_a = &htim1, .ch_a = TIM_CHANNEL_4,   /* IN1 = PE14 */
        .htim_b = &htim1, .ch_b = TIM_CHANNEL_3,   /* IN2 = PE13 */
    },
    [MOTOR_M2_LB] = {
        .id    = MOTOR_M2_LB,
        .htim_a = &htim1, .ch_a = TIM_CHANNEL_2,   /* IN1 = PE11 */
        .htim_b = &htim1, .ch_b = TIM_CHANNEL_1,   /* IN2 = PE9  */
    },
};

/* ---------------------------------------------------------------------------
 * 输出层：把一个有符号的 PWM 值写到双通道
 *
 *   out > 0   IN1 出波，IN2 = 0        → 正转
 *   out < 0   IN1 = 0，IN2 出波        → 反转
 *   out == 0  IN1 = IN2 = 1            → 刹车（低边短接绕组）
 *
 * 注意"0"是刹车不是滑行：prj 的短刹车语义在这里用双通道全 1 实现。
 * 真正的滑行（全 0）只在故障或上电未初始化时使用。
 * ------------------------------------------------------------------------- */
static void motor_apply(const Motor *m, int32_t out)
{
    uint32_t duty;

    if (out > PWM_OUT_MAX)  out = PWM_OUT_MAX;
    if (out < -PWM_OUT_MAX) out = -PWM_OUT_MAX;

    if (out > 0) {
        duty = (uint32_t)((int64_t)out * PWM_PERIOD / PWM_OUT_MAX);
        if (duty < PWM_MIN_DUTY) duty = PWM_MIN_DUTY;
        if (duty > PWM_MAX_DUTY) duty = PWM_MAX_DUTY;
        __HAL_TIM_SET_COMPARE(m->htim_a, m->ch_a, duty);
        __HAL_TIM_SET_COMPARE(m->htim_b, m->ch_b, 0);
    } else if (out < 0) {
        duty = (uint32_t)((int64_t)(-out) * PWM_PERIOD / PWM_OUT_MAX);
        if (duty < PWM_MIN_DUTY) duty = PWM_MIN_DUTY;
        if (duty > PWM_MAX_DUTY) duty = PWM_MAX_DUTY;
        __HAL_TIM_SET_COMPARE(m->htim_a, m->ch_a, 0);
        __HAL_TIM_SET_COMPARE(m->htim_b, m->ch_b, duty);
    } else {
        /* 刹车：两路都写满，低边 MOS 同时导通，绕组短路制动 */
        __HAL_TIM_SET_COMPARE(m->htim_a, m->ch_a, PWM_PERIOD);
        __HAL_TIM_SET_COMPARE(m->htim_b, m->ch_b, PWM_PERIOD);
    }
}

/* 滑行：两路都 0，电机自由转动（仅用于上电初始化和故障保护） */
static void motor_coast(const Motor *m)
{
    __HAL_TIM_SET_COMPARE(m->htim_a, m->ch_a, 0);
    __HAL_TIM_SET_COMPARE(m->htim_b, m->ch_b, 0);
}

uint8_t motor_power_enabled(void)
{
    /* PD3 = ENABLE，三脚拨动开关：ON → 0（使能），OFF → 1（禁用）
     * 板上 R12 10K 上拉到 3V3，开关另一脚接地，所以只有 0/1 两态，不会悬空。 */
    return (HAL_GPIO_ReadPin(ENABLE_GPIO_Port, ENABLE_Pin) == GPIO_PIN_RESET) ? 1u : 0u;
}

void motor_control_init(void)
{
    for (int i = 0; i < MOTOR_COUNT; ++i) {
        Motor *m = &g_motors[i];

        /* 先滑行，再启动 PWM —— 顺序很重要：
         * 通道未启动时引脚是中间态，直接启动会让电机瞬间抖一下。 */
        motor_coast(m);

        HAL_TIM_PWM_Start(m->htim_a, m->ch_a);
        HAL_TIM_PWM_Start(m->htim_b, m->ch_b);

        /* 编码器 */
        encoder_init(&m->encoder, (i == MOTOR_M1_RB) ? &htim5 : &htim2);

        /* PID */
        pid_init(&m->pid, MOTOR_KP_DEFAULT, MOTOR_KI_DEFAULT, MOTOR_KD_DEFAULT);
        m->pid.out_min = -(float)PWM_OUT_MAX;
        m->pid.out_max =  (float)PWM_OUT_MAX;

        m->ff_gain       = MOTOR_FF_GAIN_DEFAULT;
        m->target_speed  = 0;
        m->ramp_target   = 0.0f;
        m->actual_speed  = 0;
        m->pwm_output    = 0;
        m->pending_target = 0;
        m->stopped       = 1;
    }

    /* 初始化完成后回到刹车态（而不是滑行），防止小车在坡道上溜车 */
    for (int i = 0; i < MOTOR_COUNT; ++i) {
        motor_apply(&g_motors[i], 0);
    }
}

Motor *motor_get(MotorID id)
{
    if ((int)id >= MOTOR_COUNT) return NULL;
    return &g_motors[id];
}

void motor_control_set_ff_gain(MotorID id, float gain)
{
    if ((int)id >= MOTOR_COUNT) return;
    g_motors[id].ff_gain = gain;
}

void motor_control_set_target(MotorID id, int16_t speed_mms)
{
    if ((int)id >= MOTOR_COUNT) return;
    Motor *m = &g_motors[id];

    /* 反向请求：先缓停到 0 并刹车，停稳后再切到新方向。
     * 直接反向会让 8870 承受反电动势冲击，电流尖峰可达额定值数倍。 */
    if (speed_mms != 0 && m->ramp_target != 0.0f &&
        ((speed_mms > 0) != (m->ramp_target > 0.0f))) {
        m->pending_target = speed_mms;
        m->target_speed   = 0;      /* 触发缓停 */
        return;
    }

    m->target_speed   = speed_mms;
    m->pending_target = 0;
    if (speed_mms != 0) {
        m->stopped = 0;
    }
}

void motor_control_stop(MotorID id)
{
    if ((int)id >= MOTOR_COUNT) return;
    Motor *m = &g_motors[id];
    m->target_speed   = 0;
    m->pending_target = 0;
}

void motor_control_stop_all(void)
{
    for (int i = 0; i < MOTOR_COUNT; ++i) {
        motor_control_stop((MotorID)i);
    }
}

void motor_control_update(void)
{
    /* 动力总开关关闭：立即滑行，不跑 PID，不保留积分。
     * 每 1ms 检查一次，开关拨到 OFF 后 1ms 内电机断电。 */
    const uint8_t power_on = motor_power_enabled();

    for (int i = 0; i < MOTOR_COUNT; ++i) {
        Motor *m = &g_motors[i];

        /* 1. 更新编码器（无论开关状态都要更新，否则重新使能后速度突变） */
        encoder_update(&m->encoder);
        m->actual_speed = (int16_t)encoder_get_wheel_speed(&m->encoder);

        if (!power_on) {
            if (m->pwm_output != 0 || !m->stopped) {
                pid_reset(&m->pid);
                m->pwm_output  = 0;
                m->ramp_target = 0.0f;
                m->stopped     = 1;
                motor_coast(m);
            }
            continue;
        }

        /* 2. 缓动：ramp_target 逐毫秒逼近 target_speed */
        {
            float target_f = (float)m->target_speed;
            if (m->ramp_target < target_f) {
                m->ramp_target += MOTOR_RAMP_UP;
                if (m->ramp_target > target_f) m->ramp_target = target_f;
            } else if (m->ramp_target > target_f) {
                m->ramp_target -= MOTOR_RAMP_DOWN;
                if (m->ramp_target < target_f) m->ramp_target = target_f;
            }
        }

        /* 3. 完全停稳：刹车并保持 */
        if (m->target_speed == 0 && m->ramp_target == 0.0f) {
            if (!m->stopped) {
                pid_reset(&m->pid);
                m->pwm_output = 0;
                m->stopped = 1;
            }
            if (m->pending_target != 0) {
                /* 反向请求：现在可以切了 */
                m->target_speed   = m->pending_target;
                m->pending_target = 0;
                m->stopped        = 0;
                /* 落到下面继续跑 PID */
            } else {
                motor_apply(m, 0);
                continue;
            }
        }

        m->stopped = 0;

        /* 4. 前馈 + PID
         * 前馈提供主要输出（由开环标定拟合），PID 只修正残差。
         * 这样响应快、且不依赖积分慢慢爬。 */
        {
            float ff      = m->ramp_target * m->ff_gain;
            float pid_out = pid_update(&m->pid, m->ramp_target,
                                       (float)m->actual_speed, MOTOR_DT);
            int32_t out = (int32_t)(ff + pid_out);

            if (out >  PWM_OUT_MAX) out =  PWM_OUT_MAX;
            if (out < -PWM_OUT_MAX) out = -PWM_OUT_MAX;
            m->pwm_output = out;
        }

        /* 5. 输出 */
        motor_apply(m, m->pwm_output);
    }
}
