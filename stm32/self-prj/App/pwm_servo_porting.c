#include "pwm_servo_porting.h"
#include "pwm_servo.h"
#include "servo_param.h"
#include "main.h"
#include "tim.h"
#include "cmsis_os.h"
#include <string.h>

/* ==========================================================================
 * PWM 舵机引脚绑定与 TIM13 启动
 * ========================================================================== */

PWMServoObjectTypeDef *pwm_servos[4];

/* 每路实测可用量程与上电初始位，数据来源见 servo_param.h 的文件头说明 */
static const int pwm_servo_range_min[4] = {
    SERVO1_PULSE_MIN, SERVO2_PULSE_MIN, SERVO3_PULSE_MIN, SERVO4_PULSE_MIN
};
static const int pwm_servo_range_max[4] = {
    SERVO1_PULSE_MAX, SERVO2_PULSE_MAX, SERVO3_PULSE_MAX, SERVO4_PULSE_MAX
};
static const int pwm_servo_init_duty[4] = {
    SERVO1_PULSE_INIT, SERVO2_PULSE_INIT, SERVO3_PULSE_INIT, SERVO4_PULSE_INIT
};

static void pwm_servo1_write_pin(uint32_t new_state)
{
    HAL_GPIO_WritePin(PWM_SERVO_1_GPIO_Port, PWM_SERVO_1_Pin, (GPIO_PinState)new_state);
}

static void pwm_servo2_write_pin(uint32_t new_state)
{
    HAL_GPIO_WritePin(PWM_SERVO_2_GPIO_Port, PWM_SERVO_2_Pin, (GPIO_PinState)new_state);
}

static void pwm_servo3_write_pin(uint32_t new_state)
{
    HAL_GPIO_WritePin(PWM_SERVO_3_GPIO_Port, PWM_SERVO_3_Pin, (GPIO_PinState)new_state);
}

static void pwm_servo4_write_pin(uint32_t new_state)
{
    HAL_GPIO_WritePin(PWM_SERVO_4_GPIO_Port, PWM_SERVO_4_Pin, (GPIO_PinState)new_state);
}

void pwm_servos_init(void)
{
    /* 静态分配，避免依赖 FreeRTOS 堆（4 个对象约 160 字节） */
    static PWMServoObjectTypeDef servo_objs[4];

    for (int i = 0; i < 4; ++i) {
        pwm_servos[i] = &servo_objs[i];
        pwm_servo_object_init(pwm_servos[i]);

        /* 收窄到本路实测量程，再把初始脉宽摆到该量程的中点，
         * 这样上电不会先跳到 1500 再被拉回
         * （SERVO4 前轮的 1500 还在行程内，但 SERVO2 的上半程 1970~2500 不允许去）。 */
        pwm_servo_set_range(pwm_servos[i], pwm_servo_range_min[i], pwm_servo_range_max[i]);
        pwm_servos[i]->current_duty = pwm_servo_init_duty[i];
        pwm_servos[i]->target_duty  = pwm_servo_init_duty[i];
        pwm_servos[i]->duty_raw     = pwm_servo_init_duty[i];
    }

    pwm_servos[0]->write_pin = pwm_servo1_write_pin;
    pwm_servos[1]->write_pin = pwm_servo2_write_pin;
    pwm_servos[2]->write_pin = pwm_servo3_write_pin;
    pwm_servos[3]->write_pin = pwm_servo4_write_pin;

    /* 上电先把 4 路都拉低，避免舵机在 TIM13 启动瞬间乱动 */
    for (int i = 0; i < 4; ++i) {
        pwm_servos[i]->write_pin(0);
    }

    __HAL_TIM_SET_COUNTER(&htim13, 0);
    __HAL_TIM_CLEAR_FLAG(&htim13, TIM_FLAG_UPDATE);
    __HAL_TIM_CLEAR_FLAG(&htim13, TIM_FLAG_CC1);
    __HAL_TIM_ENABLE_IT(&htim13, TIM_IT_UPDATE);
    __HAL_TIM_ENABLE_IT(&htim13, TIM_IT_CC1);
    __HAL_TIM_ENABLE(&htim13);
}

void pwm_servos_force_duty(uint8_t idx, uint32_t us)
{
    if (idx > 3u || pwm_servos[idx] == NULL) {
        return;
    }

    PWMServoObjectTypeDef *s = pwm_servos[idx];

    /* 按本路实测量程钳位，别让标定命令把舵机顶到结构上 */
    if (us > (uint32_t)s->max_duty) {
        us = (uint32_t)s->max_duty;
    } else if (us < (uint32_t)s->min_duty) {
        us = (uint32_t)s->min_duty;
    }

    /* 三处一起改 + 停掉缓动：只改 duty_raw 会被下一帧的
     * pwm_servo_duty_compare() 按 current_duty 重算覆盖回去。 */
    s->current_duty = (int)us;
    s->target_duty  = (int)us;
    s->duty_raw     = (int)us;
    s->is_running   = false;
    s->inc_times    = 0;
    s->duty_changed = false;
}