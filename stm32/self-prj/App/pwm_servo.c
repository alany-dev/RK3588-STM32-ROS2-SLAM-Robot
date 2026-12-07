#include "pwm_servo.h"
#include <string.h>

/* ==========================================================================
 * PWM 舵机缓动与限幅
 *
 * 逻辑照搬 TARS 的 pwm_servo.c（已验证），只把注释改写清楚。
 * ========================================================================== */

void pwm_servo_duty_compare(PWMServoObjectTypeDef *self)
{
    if (self->duty_changed) {
        self->duty_changed = false;
        self->inc_times = (int)(self->duration / 20u);   /* 20ms 一帧 */
        if (self->inc_times < 1) {
            self->inc_times = 1;
        }

        if (self->target_duty > self->current_duty) {
            self->duty_inc = (float)(self->target_duty - self->current_duty);
        } else {
            self->duty_inc = (float)(self->current_duty - self->target_duty);
        }
        self->duty_inc /= (float)self->inc_times;
        self->is_running = true;
    }

    if (self->is_running) {
        --self->inc_times;
        if (self->inc_times == 0) {
            self->current_duty = self->target_duty;
            self->is_running   = false;
        } else {
            if (self->target_duty > self->current_duty) {
                self->current_duty = self->target_duty
                                   - (int)(self->duty_inc * (float)self->inc_times);
            } else {
                self->current_duty = self->target_duty
                                   + (int)(self->duty_inc * (float)self->inc_times);
            }
        }
    }

    self->duty_raw = self->current_duty + self->offset;

    /* 偏移叠加后仍要限幅：offset 是补安装误差的，不能把舵机顶到结构 */
    if (self->duty_raw > self->max_duty) {
        self->duty_raw = self->max_duty;
    } else if (self->duty_raw < self->min_duty) {
        self->duty_raw = self->min_duty;
    }
}

void pwm_servo_set_range(PWMServoObjectTypeDef *self, int min_duty, int max_duty)
{
    /* 先钳到通用极限，再检查合法性 */
    min_duty = min_duty < PWM_SERVO_ABS_MIN_DUTY ? PWM_SERVO_ABS_MIN_DUTY
             : (min_duty > PWM_SERVO_ABS_MAX_DUTY ? PWM_SERVO_ABS_MAX_DUTY : min_duty);
    max_duty = max_duty < PWM_SERVO_ABS_MIN_DUTY ? PWM_SERVO_ABS_MIN_DUTY
             : (max_duty > PWM_SERVO_ABS_MAX_DUTY ? PWM_SERVO_ABS_MAX_DUTY : max_duty);

    if (min_duty >= max_duty) {
        return;     /* 非法区间：保持原量程，避免舵机被锁死在一侧 */
    }

    self->min_duty = min_duty;
    self->max_duty = max_duty;

    /* 当前值若越界，拉回量程内，避免新的限制点落在实际中点之外 */
    if (self->current_duty < min_duty) {
        self->current_duty = min_duty;
    } else if (self->current_duty > max_duty) {
        self->current_duty = max_duty;
    }
    self->target_duty  = self->current_duty;
    self->duty_raw     = self->current_duty;
    self->duty_changed = false;
    self->is_running   = false;
}

void pwm_servo_set_position(PWMServoObjectTypeDef *self, uint32_t duty, uint32_t duration)
{
    duration = duration < 20u ? 20u : (duration > 30000u ? 30000u : duration);

    /* 按本路量程钳位（不是驱动通用极限 500..2500） */
    if (duty > (uint32_t)self->max_duty) {
        duty = (uint32_t)self->max_duty;
    } else if (duty < (uint32_t)self->min_duty) {
        duty = (uint32_t)self->min_duty;
    }

    /* 目标没变就直接返回，**不要打断正在进行的缓动**。
     *
     * 这条早退是必须的：上层（ackermann_update / gimbal_update）每个控制周期
     * 都会拿当前角度算一次脉宽下发，角度不变时下发的是同一个值。
     * 若在这里无条件置 duty_changed，TIM13 的 ISR 每帧都会重算 inc_times，
     * 把「100ms 匀速走完」变成「每帧只走剩余距离的 1/inc_times」的指数逼近，
     * 且 current_duty == target_duty 的收尾赋值永远轮不到，舵机会一直差一点点。 */
    if (duty == (uint32_t)self->target_duty && duration == self->duration) {
        return;
    }

    self->target_duty  = (int)duty;
    self->duration     = duration;
    self->duty_changed = true;
}

void pwm_servo_set_offset(PWMServoObjectTypeDef *self, int offset)
{
    offset = offset < -100 ? -100 : (offset > 100 ? 100 : offset);
    self->offset = offset;
}

void pwm_servo_object_init(PWMServoObjectTypeDef *obj)
{
    memset(obj, 0, sizeof(PWMServoObjectTypeDef));
    obj->current_duty = 1500;
    obj->duty_raw     = 1500;
    obj->min_duty     = PWM_SERVO_ABS_MIN_DUTY;
    obj->max_duty     = PWM_SERVO_ABS_MAX_DUTY;
}