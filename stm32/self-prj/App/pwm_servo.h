#ifndef __PWM_SERVO_H__
#define __PWM_SERVO_H__

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>

/* ==========================================================================
 * PWM 舵机（软 PWM，TIM13 分时轮转）
 *
 * 产生方式
 * --------
 *   TIM13: PSC=83 → 1MHz（1 count = 1µs），ARR=6666 → 每时隙 6.667ms
 *   3 个时隙凑成 20ms = 50Hz 帧
 *
 *   UPDATE 中断（时隙开始）：GPIO 拉高，CCR1 = 目标脉宽(µs)
 *   CC1    中断（脉宽结束）：GPIO 拉低，切换到下一个时隙/舵机
 *
 * 注意"舵机"在本模块是"一路 PWM 输出"，不一定是真的舵机。
 * ========================================================================== */

/* 驱动保证的通用极限（µs）。具体量程由 servo_param.h 收窄 */
#define PWM_SERVO_ABS_MIN_DUTY      500
#define PWM_SERVO_ABS_MAX_DUTY      2500

/**
 * 缓动参数
 *   每 20ms（一帧）调用一次 pwm_servo_duty_compare()
 *   duration 是总时长(ms)，inc_times = duration / 20 即需要多少帧走完
 */
typedef struct PWMServoObject PWMServoObjectTypeDef;

struct PWMServoObject {
    int id;             /**< 舵机 ID */
    int offset;         /**< 用户偏移量，±100µs */
    int target_duty;    /**< 目标脉宽 */
    int current_duty;   /**< 当前脉宽（缓动中） */
    int duty_raw;       /**< 最终写入值 = current + offset，已限幅 */
    int min_duty;       /**< 本路量程下限（µs） */
    int max_duty;       /**< 本路量程上限（µs） */

    uint32_t duration;  /**< 缓动总时长(ms)，20..30000 */
    float duty_inc;     /**< 每帧增量 */
    int  inc_times;     /**< 剩余帧数 */
    bool is_running;    /**< 1 = 缓动中 */
    bool duty_changed;  /**< 1 = 目标已更新，待重算 */

    /** 输出回调：写 GPIO 电平（0 或 1） */
    void (*write_pin)(uint32_t new_state);
};

void pwm_servo_object_init(PWMServoObjectTypeDef *obj);

/** 每 20ms 调用一次：计算缓动并更新 duty_raw */
void pwm_servo_duty_compare(PWMServoObjectTypeDef *self);

/** 设置本路量程（µs）。非法区间（min >= max）保持原量程 */
void pwm_servo_set_range(PWMServoObjectTypeDef *self, int min_duty, int max_duty);

/** 设置舵机角度（脉宽 µs）+ 缓动时长 ms */
void pwm_servo_set_position(PWMServoObjectTypeDef *self, uint32_t duty, uint32_t duration);

/** 设置偏移（µs），±100 */
void pwm_servo_set_offset(PWMServoObjectTypeDef *self, int offset);

#ifdef __cplusplus
}
#endif

#endif /* __PWM_SERVO_H__ */