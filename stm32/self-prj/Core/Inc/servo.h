#ifndef __SERVO_H__
#define __SERVO_H__

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

// 4 路软件 PWM 舵机，TIM13 分时扫描（3 路有效，50Hz）
// SERVO1 PA11 未接线；SERVO2 PA12 云台俯仰；SERVO3 PC8 云台水平；SERVO4 PC9 前轮转向
#define SERVO_COUNT              4
#define SERVO_IDX_UNUSED         0
#define SERVO_IDX_GIMBAL_PITCH   1
#define SERVO_IDX_GIMBAL_PAN     2
#define SERVO_IDX_STEERING       3

// 出厂默认脉宽（µs）：MIN/MAX 为实测机械极限，INIT 为实车标定中位。
// 中位不一定是 MIN/MAX 中点（安装角/舵盘花键决定），不得按通用 1500µs 改。
// 运行时可通过 CAN 0x104 标定并保存到 Flash（见 calib.h），这些宏仅作默认值。
#define SERVO1_PULSE_MIN         500
#define SERVO1_PULSE_MAX         2500
#define SERVO1_PULSE_INIT        1500

#define SERVO2_PULSE_MIN         940
#define SERVO2_PULSE_MAX         1970
#define SERVO2_PULSE_INIT        1455

#define SERVO3_PULSE_MIN         700
#define SERVO3_PULSE_MAX         2100
#define SERVO3_PULSE_INIT        1400

// SERVO4 660..2210 是实测机械极限，不能按通用 500..2500 放开
#define SERVO4_PULSE_MIN         660
#define SERVO4_PULSE_MAX         2210
#define SERVO4_PULSE_INIT        1435

void servo_init(void);
/* Start the TIM13 scan after all power-up initialization is complete so the
 * servos see a clean first pulse at their calibrated centers. */
void servo_start(void);
void servo_set_pulse_us(uint8_t idx, uint16_t us);
uint16_t servo_get_pulse_us(uint8_t idx);
void servo_tim13_update_isr(void);

/* Calibration hook: write a raw pulse (already range-checked by calib.c) to
 * one channel, bypassing the normal min/max clamp and the 20 ms command
 * target. Cleared automatically when the calibration session ends. */
void servo_set_raw_us(uint8_t idx, uint16_t us);
void servo_clear_all_raw(void);
void servo_clear_raw(uint8_t idx);
/* Pause/re-arm the scan at center values around flash erase (servo update
 * interrupt cannot run while the sector is erased). */
void servo_pause_outputs(void);
void servo_resume_outputs(void);

#ifdef __cplusplus
}
#endif

#endif /* __SERVO_H__ */
