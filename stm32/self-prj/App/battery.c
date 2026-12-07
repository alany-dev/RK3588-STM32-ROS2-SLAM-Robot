#include "battery.h"
#include "adc.h"
#include <string.h>

/* ==========================================================================
 * 电池电压测量
 *
 * ADC1 配置（见 CubeMX）：
 *   - ScanConvMode = ENABLE，NbrOfConversion = 2
 *   - Rank1 = VREFINT，Rank2 = Channel 8 (PB0)
 *   - 两路采样时间均 480 cycles，ADC clock = PCLK2/4 = 21MHz
 *   - EOCSelection = EOC_SINGLE_CONV
 *
 * 读法注意
 * --------
 * EOC_SINGLE_CONV 意味着每转换完一个通道就置位 EOC，DR 里是刚转完的那个值。
 * 所以必须「轮询 → 取值」两次：第一次拿 Rank1(VREFINT)，第二次拿 Rank2(IN8)。
 * 只读一次 DR 会拿到 VREFINT，把电池电压算成 1.21V。
 * ========================================================================== */

static Battery s_bat;

void battery_init(void)
{
    memset(&s_bat, 0, sizeof(s_bat));
}

void battery_update(void)
{
    uint16_t raw_vref = 0;
    uint16_t raw_in8  = 0;
    uint16_t vdda_mv;
    uint32_t vbat_mv;

    if (HAL_ADC_Start(&hadc1) != HAL_OK) {
        return;
    }

    /* Rank1: VREFINT */
    if (HAL_ADC_PollForConversion(&hadc1, 10) != HAL_OK) {
        (void)HAL_ADC_Stop(&hadc1);
        return;
    }
    raw_vref = (uint16_t)HAL_ADC_GetValue(&hadc1);

    /* Rank2: IN8 (PB0) */
    if (HAL_ADC_PollForConversion(&hadc1, 10) != HAL_OK) {
        (void)HAL_ADC_Stop(&hadc1);
        return;
    }
    raw_in8 = (uint16_t)HAL_ADC_GetValue(&hadc1);

    (void)HAL_ADC_Stop(&hadc1);

    if (raw_vref == 0u) {
        return;     /* VREFINT 读不到，数据不可信 */
    }

    /* VDDA = VREFINT 标称值 × 满量程 / VREFINT 读数 */
    vdda_mv = (uint16_t)(((uint32_t)BATTERY_VREFINT_MV * 4095u) / raw_vref);

    /* V(PB0) = raw_in8 × VDDA / 4095，再乘分压比 */
    vbat_mv = ((uint32_t)raw_in8 * vdda_mv * 11u) / 4095u;

    s_bat.raw_vrefint = raw_vref;
    s_bat.raw_in8     = raw_in8;
    s_bat.vdda_mv     = vdda_mv;
    s_bat.vbat_mv     = (uint16_t)(vbat_mv > 65535u ? 65535u : vbat_mv);
    s_bat.valid       = 1u;
}

const Battery *battery_get(void)
{
    return &s_bat;
}

uint8_t battery_is_low(void)
{
    if (!s_bat.valid) {
        return 0u;      /* 还没读到，不报警 */
    }
    return (s_bat.vbat_mv < BATTERY_LOW_MV) ? 1u : 0u;
}