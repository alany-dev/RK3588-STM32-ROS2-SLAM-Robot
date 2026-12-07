#ifndef __ACKERMANN_H__
#define __ACKERMANN_H__

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include "pwm_servo.h"

/* ==========================================================================
 * 阿克曼底盘运动学（后轮差速驱动 + 前轮转向）
 *
 * 几何定义
 * --------
 *        ┌─────────────┐  ← 前轴，转向轮
 *        │   δ         │
 *   ┌────┴─────────────┴────┐
 *   │                       │
 *   │        ↑ v            │  轴距 L
 *   │        ω              │
 *   │                       │
 *   ├───────────────────────┤  ← 后轴，驱动轮
 *   │   v_L         v_R     │
 *   └───────────────────────┘
 *        ←── W（轮距）──→
 *
 * 运动学
 * ------
 *   ω = v·tan(δ) / L          （车体角速度）
 *   v_L = v - ω·W/2           （左后轮线速度）
 *   v_R = v + ω·W/2           （右后轮线速度）
 *
 *   rps = v / (π·D)           （轮子转速，D 为轮径）
 *
 * 三个必须处理的边界
 * -----------------
 *   1. ω=0 → δ=0，退化为直行
 *   2. v=0 且 ω≠0（原地转）→ **阿克曼做不到**，必须拒绝
 *   3. |δ| > δ_max → 优先削 ω（不是削 v），否则指令与实际航向不一致
 * ========================================================================== */

/* ---------------------------------------------------------------------------
 * 几何常数 —— **全部待实车测量**，见 docs/calibration 计划
 *
 * 下面填的是占位值，来自常见阿克曼小车，装车后必须用卷尺量：
 *   - L：前轴中心到后轴中心
 *   - W：左后轮中心到右后轮中心
 *   - D：车轮直径（或量周长除以 π）
 * ------------------------------------------------------------------------- */
#define ACKERMANN_WHEELBASE_MM      218.0f   /* L 轴距 */
#define ACKERMANN_TRACK_MM          195.0f   /* W 轮距 */
#define ACKERMANN_WHEEL_DIAMETER_MM  65.0f   /* D 轮径 */

/** 车轮周长（mm） */
#define ACKERMANN_WHEEL_CIRC_MM     (3.14159265f * ACKERMANN_WHEEL_DIAMETER_MM)

/** 前轮最大转角（弧度）。由 SERVO4 的 660..2210 脉宽范围反推，装车后实测 */
#define ACKERMANN_STEER_MAX_RAD     (25.0f * 0.0174532925f)

/**
 * 低速阈值（mm/s）
 *
 * v 低于此值时 tan(δ) 对 v 的量化噪声极其敏感（r = v/ω 会剧烈跳动），
 * 所以此时锁住 δ 不变，只调轮速。
 */
#define ACKERMANN_V_MIN_MMS         20.0f

/** 角速度上限（rad/s），防止指令突变 */
#define ACKERMANN_OMEGA_MAX         2.0f

/* ---------------------------------------------------------------------------
 * 转向舵机 → 转角 的标定
 *
 * 位置-脉宽近似线性：pulse = center + δ_deg · k
 *
 * 两个端点由实测得到（见 calibration 计划）：
 *   左打死  → SERVO4_PULSE_MIN
 *   右打死  → SERVO4_PULSE_MAX
 * 注意"左打死"对应正转角还是负转角，取决于舵机安装方向，**装车后确认**。
 * ------------------------------------------------------------------------- */

/** 每度转角对应的脉宽增量（µs/°，正号 = 左转脉宽增大） */
#define ACKERMANN_STEER_US_PER_DEG   ((SERVO4_PULSE_MAX - SERVO4_PULSE_MIN) \
                                      / (2.0f * 25.0f))

/** 机械中心脉宽（µs），上电初始位 */
#define ACKERMANN_STEER_CENTER_US    SERVO4_PULSE_INIT

/* ---------------------------------------------------------------------------
 * 状态
 * ------------------------------------------------------------------------- */
typedef struct {
    float wheelbase_mm;
    float track_mm;
    float wheel_circ_mm;
    float steer_max_rad;
    float steer_us_per_deg;
    int   steer_center_us;

    float v_mms;            /* 当前线速度指令 */
    float omega_rads;       /* 当前角速度指令 */
    float steer_rad;        /* 当前前轮转角 */

    uint8_t enabled;        /* 0 = 停止响应，用于急停/开关断开 */
} Ackermann;

/* ---------------------------------------------------------------------------
 * 公共 API
 * ------------------------------------------------------------------------- */

/** 初始化（填几何常数、上电回中） */
void ackermann_init(void);

/**
 * 设置速度与角速度指令（v: mm/s，ω: rad/s）。
 *
 * 内部处理：
 *   - 原地转请求（v≈0 且 ω≠0）→ 拒绝，保持原状态
 *   - |δ| 超限 → 削 ω 而不是削 v
 *   - 计算 v_L/v_R 并下发到 motor_control_set_target()
 *
 * 在 cmd 任务或 cantx 任务的 0x104 处理里调用。
 */
void ackermann_set_cmd(float v_mms, float omega_rads);

/**
 * 直接设置前轮转角（rad），由上位机算好时使用。
 * 内部只做限幅与轮速分配。
 */
void ackermann_set_steer(float steer_rad);

/** 停止：转向回中，两轮速度清零 */
void ackermann_stop(void);

/** 使能/失能（急停时置 0） */
void ackermann_set_enabled(uint8_t en);

/** 取当前状态（只读） */
const Ackermann *ackermann_get(void);

/** 每 20ms 调用一次：把 steer_rad 换算成 SERVO4 脉宽并下发 */
void ackermann_update(void);

#ifdef __cplusplus
}
#endif

#endif /* __ACKERMANN_H__ */