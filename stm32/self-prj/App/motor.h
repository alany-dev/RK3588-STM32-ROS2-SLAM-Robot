#ifndef __MOTOR_H__
#define __MOTOR_H__

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include "tim.h"
#include "encoder.h"
#include "pid.h"

/* ==========================================================================
 * 直流电机驱动（8870 双 PWM 型）
 *
 * 与 prj 的根本差异
 * -----------------
 *   prj    ：每电机 1 路 PWM（TIM1_CHx）+ 2 个 GPIO 定方向（TB6612 风格）
 *   本板   ：每电机 2 路 PWM（8870 半桥），一个方向通道出占空比、另一个置 0
 *
 * 所以 prj 的 motor_set_direction() / motor_set_pwm() 那套整层作废，
 * 换成 motor_apply()：按 pwm_output 的正负决定哪一路出波。
 *
 * 硬件映射（图纸第 3 页，逐脚核实）
 * --------------------------------
 *   M1 (U5)  IN2=PE13/TIM1_CH3   IN1=PE14/TIM1_CH4
 *   M2 (U10) IN2=PE9 /TIM1_CH1   IN1=PE11/TIM1_CH2
 *
 * 驱动语义
 * --------
 *   正转  IN1 = PWM, IN2 = 0
 *   反转  IN1 = 0,   IN2 = PWM
 *   刹车  IN1 = IN2 = 1        （低边 MOS 短接绕组）
 *   滑行  IN1 = IN2 = 0
 *
 * 注意 M1 与 M2 的 IN1/IN2 极性相反（图纸如此，不是笔误），
 * 由 MOTOR_CFG 表里的 ch_a/ch_b 顺序吸收，上层不用关心。
 * ========================================================================== */

/** 定时器周期：168MHz / (16799+1) = 10 kHz */
#define PWM_PERIOD              16799

/** pwm_output 的量纲上限（±1000 = ±100% 占空比） */
#define PWM_OUT_MAX             1000

/**
 * 占空比上限：60%
 *
 * 为什么不是 100%：8870 在接近满占空比时自举电容充电时间不足，
 * 高边 MOS 会掉驱动；同时 60% 已能给到电机额定电压的 60%，
 * 阿克曼小车用不到更高。prj 同样是 60%（PWM_MAX_DUTY 10079）。
 */
#define PWM_MAX_DUTY            ((PWM_PERIOD * 60) / 100)

/**
 * 占空比下限：5%
 *
 * 低于此值电机只发"嗡嗡"声不转（静摩擦 + 死区），白耗电还发热。
 * prj 是 840/16799 ≈ 5%。
 */
#define PWM_MIN_DUTY            ((PWM_PERIOD * 5) / 100)

/** PID 控制周期（秒）。motor_control_update() 每 1ms 调一次 */
#define MOTOR_DT                0.001f

/** 目标速度缓动速率（mm/s 每毫秒）。加速慢、减速快，避免冲击 */
#define MOTOR_RAMP_UP           0.5f
#define MOTOR_RAMP_DOWN         1.0f

/** 前馈增益默认值（由开环标定拟合得到，R²=0.96） */
#define MOTOR_FF_GAIN_DEFAULT   1.24f

/** 默认 PID 参数 */
#define MOTOR_KP_DEFAULT        4.0f
#define MOTOR_KI_DEFAULT        5.0f
#define MOTOR_KD_DEFAULT        0.01f

/** 电机编号 */
typedef enum {
    MOTOR_M1_RB = 0,    /* 右后（U5，PE13/PE14） */
    MOTOR_M2_LB,        /* 左后（U10，PE9/PE11） */
    MOTOR_COUNT
} MotorID;

typedef struct {
    MotorID  id;
    TIM_HandleTypeDef *htim_a;  /* IN1 所在定时器 */
    uint32_t ch_a;              /* IN1 通道 */
    TIM_HandleTypeDef *htim_b;  /* IN2 所在定时器 */
    uint32_t ch_b;              /* IN2 通道 */

    Encoder  encoder;           /* 编码器（含 htim） */

    PID      pid;
    float    ff_gain;           /* 前馈增益 */

    int16_t  target_speed;      /* 目标线速度 mm/s（外部写入） */
    float    ramp_target;       /* 缓动后的目标 mm/s */
    int16_t  actual_speed;      /* 实测线速度 mm/s */
    int32_t  pwm_output;        /* 输出 [-1000, 1000] */

    int16_t  pending_target;    /* 反向时暂存的目标，等停稳后再切 */
    uint8_t  stopped;           /* 1 = 已停稳并进入刹车态 */
} Motor;

/** 上电初始化：绑定定时器通道、启动 PWM 与编码器、清零输出 */
void motor_control_init(void);

/** 1 kHz 调用：读编码器 → PID + 前馈 → 输出到双 PWM */
void motor_control_update(void);

/** 设置目标线速度（mm/s），内部处理反向先停 */
void motor_control_set_target(MotorID id, int16_t speed_mms);

/** 调整前馈增益（上位机在线标定用） */
void motor_control_set_ff_gain(MotorID id, float gain);

/** 单电机停止（缓停到 0 后刹车） */
void motor_control_stop(MotorID id);

/** 全部停止 */
void motor_control_stop_all(void);

/** 取电机对象指针，越界返回 NULL */
Motor *motor_get(MotorID id);

/** 动力总开关状态：1 = 允许输出。PD3 低电平有效 */
uint8_t motor_power_enabled(void);

#ifdef __cplusplus
}
#endif

#endif /* __MOTOR_H__ */
