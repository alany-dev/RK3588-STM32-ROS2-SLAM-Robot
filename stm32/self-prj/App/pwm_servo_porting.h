#ifndef __PWM_SERVO_PORTING_H__
#define __PWM_SERVO_PORTING_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "pwm_servo.h"

/* ==========================================================================
 * PWM 舵机引脚绑定与 TIM13 启动
 * ========================================================================== */

/** 4 路舵机对象（SERVO1..SERVO4） */
extern PWMServoObjectTypeDef *pwm_servos[4];

/** 初始化：绑定 GPIO、收窄量程、启动 TIM13 分时轮转 */
void pwm_servos_init(void);

/**
 * 强制把第 idx 路（0..3）打到 us 脉宽，**不走缓动**。
 *
 * 专供标定用（找机械中位、找左右极限）。标定时要的是「打一下就停在那」，
 * 缓动会让人分不清是舵机没到位还是还没走完。
 *
 * 实现上必须把 current/target/duty_raw 三处一起改：
 * TIM13 中断每帧调 pwm_servo_duty_compare()，它会用 current_duty 重算
 * duty_raw 覆盖掉只改了 duty_raw 的值。
 *
 * us 会先按该路 servo_param.h 的量程钳位。
 */
void pwm_servos_force_duty(uint8_t idx, uint32_t us);

#ifdef __cplusplus
}
#endif

#endif /* __PWM_SERVO_PORTING_H__ */