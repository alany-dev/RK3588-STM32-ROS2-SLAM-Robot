#ifndef __ENCODER_H__
#define __ENCODER_H__

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include "tim.h"

/* ==========================================================================
 * 机械常数 —— 全部待实测，见 docs/calibration.md
 *
 * ⚠️ 这里的三组数字是本板（v1.2 + 用户电机）的占位值，
 *    与 prj 的 65mm / 30:1 / 44CPR 完全不同，**不要照抄 prj**。
 * ========================================================================== */

/** 车轮直径（mm）。卷尺量，或滚动一周量周长后除以 π */
#define WHEEL_DIAMETER_MM       65.0f

/** 车轮周长（mm） */
#define WHEEL_CIRCUMFERENCE_MM  (3.14159265f * WHEEL_DIAMETER_MM)

/** 减速比：电机轴转 GEAR_RATIO 圈 = 车轮转 1 圈 */
#define GEAR_RATIO              30u

/**
 * 编码器每转计数（CPR）—— **电机轴** 一圈的计数，已含四倍频。
 *
 * 算法：CPR = 编码器线数 × 4
 *   1024 线 → 4096
 *
 * ⚠️ 待确认：用户说的"1024 线"是电机轴还是输出轴。
 *    - 若是电机轴线数  → CPR = 1024 × 4 = 4096
 *    - 若已是输出轴 CPR → 直接填实测值
 * 用「手推车走 1m，读总计数」反推最可靠（见 docs/calibration.md §2）。
 */
#define ENC_CPR                 4096

/** 测速滑窗长度（采样点数），encoder_update() 每 1ms 调一次 → 10ms 窗 */
#define ENC_WINDOW_MS           10

/**
 * 每毫秒采样一次，窗口 ENC_WINDOW_MS 内的计数和 sum 换算成电机轴 RPM：
 *   rpm = (sum / ENC_CPR) * (60000 / ENC_WINDOW_MS)
 *       = sum * 6000 / ENC_CPR
 */
#define ENC_RPM_SCALE           (6000.0f / (float)ENC_CPR)

typedef struct {
    TIM_HandleTypeDef *htim;
    int16_t  delta;             /* 本次 1ms 的计数增量 */
    int16_t  history[ENC_WINDOW_MS];  /* 滑窗环形缓冲 */
    int32_t  sum;               /* 窗口内增量和 */
    int16_t  cnt_last;          /* 上次 CNT 快照（int16 截断，依赖 ARR=65535） */
    uint8_t  idx;               /* 环形缓冲写指针 */
    float    rpm;               /* 电机轴转速（RPM，滤波后） */
    float    wheel_speed;       /* 车轮线速度（mm/s） */
} Encoder;

void    encoder_init(Encoder *e, TIM_HandleTypeDef *htim);
void    encoder_update(Encoder *e);      /* 每 1ms 调一次 */
float   encoder_get_rpm(const Encoder *e);
float   encoder_get_wheel_speed(const Encoder *e);
int32_t encoder_get_sum(const Encoder *e);
void    encoder_reset(Encoder *e);

#ifdef __cplusplus
}
#endif

#endif /* __ENCODER_H__ */
