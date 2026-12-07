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

#ifdef __cplusplus
}
#endif

#endif /* __PWM_SERVO_PORTING_H__ */