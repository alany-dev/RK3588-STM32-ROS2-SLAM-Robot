#include "encoder.h"
#include "calib.h"
#include <string.h>

#define ENC_WINDOW_MS   10    // 10 个 1ms 采样
/* RPM = sum / CPR * (60*1000 / WINDOW_MS). CPR = encoder_lines * 4 comes from
 * the runtime calibration table so wheel diameter / gear ratio can be changed
 * from the host without a firmware rebuild. */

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
    e->delta = cnt_now - e->cnt_last;
    e->cnt_last = cnt_now;

    // Sliding window
    e->sum -= e->history[e->idx];
    e->sum += e->delta;
    e->history[e->idx] = e->delta;
    e->idx = (e->idx + 1) % ENC_WINDOW_MS;

    const CalibConfig *cfg = calib_get();
    const unsigned lines = (cfg->encoder_lines > 0u) ? cfg->encoder_lines : 1u;
    // Motor-shaft RPM
    e->rpm = (float)e->sum * (6000.0f / (4.0f * (float)lines));
    // Wheel linear speed (mm/s): motor_rpm * circumference / (60 * gear_ratio)
    const float circumference = 3.14159265f * (float)cfg->wheel_diameter_x100 / 100.0f;
    const float gear = (float)cfg->gear_ratio_x100 / 100.0f;
    e->wheel_speed = e->rpm * circumference / (60.0f * gear);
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
    memset(e->history, 0, sizeof(e->history));
    e->cnt_last = (int16_t)e->htim->Instance->CNT;
}
