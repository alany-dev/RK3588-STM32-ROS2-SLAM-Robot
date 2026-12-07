#include "encoder.h"
#include <string.h>

/* ==========================================================================
 * 编码器测速（硬件无关）
 *
 * 计数模型：定时器工作在 Encoder Mode TI12（四倍频），ARR = 65535。
 * 每 1ms 读一次 CNT，用 int16_t 做差分：
 *   - 依赖「计到 65536 回绕」这一事实，所以 ARR 必须是 65535（见 .ioc）
 *   - 1ms 内脉冲数远小于 32767，int16 差分不会溢出
 *   - 不需要溢出中断
 * ========================================================================== */

void encoder_init(Encoder *e, TIM_HandleTypeDef *htim)
{
    memset(e, 0, sizeof(Encoder));
    e->htim     = htim;
    e->cnt_last = (int16_t)htim->Instance->CNT;
    HAL_TIM_Encoder_Start(htim, TIM_CHANNEL_ALL);
}

void encoder_update(Encoder *e)
{
    int16_t cnt_now = (int16_t)__HAL_TIM_GET_COUNTER(e->htim);
    e->delta = (int16_t)(cnt_now - e->cnt_last);
    e->cnt_last = cnt_now;

    /* 滑窗：减掉最老的，加入最新的 */
    e->sum -= e->history[e->idx];
    e->sum += e->delta;
    e->history[e->idx] = e->delta;
    e->idx = (uint8_t)((e->idx + 1u) % ENC_WINDOW_MS);

    /* 电机轴 RPM */
    e->rpm = (float)e->sum * ENC_RPM_SCALE;

    /* 车轮线速度（mm/s）：电机轴 RPM / 减速比 → 轮轴 RPM → × 周长 / 60 */
    e->wheel_speed = e->rpm * WHEEL_CIRCUMFERENCE_MM / (60.0f * (float)GEAR_RATIO);
}

float encoder_get_rpm(const Encoder *e)
{
    return e->rpm;
}

float encoder_get_wheel_speed(const Encoder *e)
{
    return e->wheel_speed;
}

int32_t encoder_get_sum(const Encoder *e)
{
    return e->sum;
}

void encoder_reset(Encoder *e)
{
    e->sum = 0;
    e->idx = 0;
    e->rpm = 0.0f;
    e->wheel_speed = 0.0f;
    memset(e->history, 0, sizeof(e->history));
    e->cnt_last = (int16_t)e->htim->Instance->CNT;
}
