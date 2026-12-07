#ifndef __BATTERY_H__
#define __BATTERY_H__

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/* ==========================================================================
 * 电池电压检测（ADC1 双通道扫描：VREFINT + IN8）
 *
 * 硬件
 * ----
 *   VIN ──[R27 100K 1%]──┬── PB0 (ADC1_IN8)
 *                        └──[R26 10K 1%]── GND
 *
 *   分压比 = (100K + 10K) / 10K = 11
 *   所以 VBAT = V(PB0) × 11
 *
 * 为什么要读 VREFINT
 * -----------------
 *   MCU 内部的 VDDA 由板上 LDO 产生，实际值在 3.25~3.35V 之间漂（±2%）。
 *   若按 3.3V 定值换算，电池电压会有同样量级的系统误差。
 *
 *   VREFINT 是芯片内部 1.21V 基准，同一个 ADC、同一次扫描里读出来，
 *   就能反推真实 VDDA：
 *       VDDA = 1.21V × 4095 / ADC_vrefint
 *   再算电池：
 *       VBAT = ADC_in8 × VDDA / 4095 × 11
 *
 *   这样能消掉 LDO 的偏差，只剩分压电阻本身的 1% 公差。
 *
 * ⚠️ VREFINT 的出厂校准值在 0x1FFF7A2A（F407），标称 1.21V。
 *    用校准值比用标称值更准，但两者差异通常 < 1%。
 * ========================================================================== */

/** 分压比（R27/R26 + 1） */
#define BATTERY_DIVIDER_RATIO   11.0f

/** VREFINT 标称电压（mV） */
#define BATTERY_VREFINT_MV      1210u

/** 12 位满量程 */
#define BATTERY_ADC_FULL_SCALE  4095.0f

/** 低电压报警阈值（mV）。4S 锂电 3.0V/cell × 4 = 12.0V，留余量到 13.0V */
#define BATTERY_LOW_MV          13000u

/** 状态 */
typedef struct {
    uint16_t vbat_mv;       /**< 电池电压（mV） */
    uint16_t vdda_mv;       /**< 实测 VDDA（mV） */
    uint16_t raw_vrefint;   /**< VREFINT 原始 ADC 值 */
    uint16_t raw_in8;       /**< IN8 原始 ADC 值 */
    uint8_t  valid;         /**< 1 = 至少成功读过一次 */
} Battery;

/** 初始化（ADC 已由 MX_ADC1_Init 配好，这里只清状态） */
void battery_init(void);

/**
 * 读一次电压。内部走双通道扫描 + 两次轮询。
 *
 * 在 1Hz 的遥测任务里调用即可，不必更频繁。
 * 阻塞时间约 2 × 480 cycles @ 21MHz ≈ 46µs，可以放在任何任务里。
 */
void battery_update(void);

/** 取状态（只读） */
const Battery *battery_get(void);

/** 是否低于报警阈值 */
uint8_t battery_is_low(void);

#ifdef __cplusplus
}
#endif

#endif /* __BATTERY_H__ */