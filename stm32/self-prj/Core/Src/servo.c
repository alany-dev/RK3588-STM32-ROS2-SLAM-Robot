#include "servo.h"
#include "tim.h"
#include "main.h"

// TIM13: PSC=83, ARR=6666 → 1µs 计数，6.667ms/时隙；3 路 = 20ms/50Hz
#include "calib.h"
#include "rtt_debug.h"

static volatile uint16_t s_pulse[SERVO_COUNT];
static volatile uint8_t  s_use_raw[SERVO_COUNT];
static uint8_t  s_slot;		// 0 未启动，1..3 对应当前输出通道
static volatile uint8_t s_paused;

/* Runtime calibration values come from calib.h; the macros are only compiled
 * defaults used by calib_init() when no flash record exists. */
static inline uint16_t pulse_min(uint8_t i)
{
	return (i == SERVO_IDX_UNUSED) ? SERVO1_PULSE_MIN : calib_get()->servo[i].min_us;
}
static inline uint16_t pulse_max(uint8_t i)
{
	return (i == SERVO_IDX_UNUSED) ? SERVO1_PULSE_MAX : calib_get()->servo[i].max_us;
}
static inline uint16_t pulse_center(uint8_t i)
{
	return (i == SERVO_IDX_UNUSED) ? SERVO1_PULSE_INIT : calib_get()->servo[i].center_us;
}

static void servo_write_pin(uint8_t idx, GPIO_PinState state)
{
	switch (idx) {
	case SERVO_IDX_UNUSED:
		HAL_GPIO_WritePin(PWM_SERVO_1_GPIO_Port, PWM_SERVO_1_Pin, state);
		break;
	case SERVO_IDX_GIMBAL_PITCH:
		HAL_GPIO_WritePin(PWM_SERVO_2_GPIO_Port, PWM_SERVO_2_Pin, state);
		break;
	case SERVO_IDX_GIMBAL_PAN:
		HAL_GPIO_WritePin(PWM_SERVO_3_GPIO_Port, PWM_SERVO_3_Pin, state);
		break;
	case SERVO_IDX_STEERING:
		HAL_GPIO_WritePin(PWM_SERVO_4_GPIO_Port, PWM_SERVO_4_Pin, state);
		break;
	default:
		break;
	}
}

void servo_init(void)
{
	/* TIM13 is prepared by MX_TIM13_Init(); hold every channel low, then load
	 * the calibrated center and start the scan. A start-up glitch on the first
	 * slot (stale CCR/CNT, pending flags) is what produced the occasional gimbal
	 * buzz at power-on, so arm the first compare before enabling the channel. */
	for (uint8_t i = 0; i < SERVO_COUNT; i++) {
		s_use_raw[i] = 0;
		s_pulse[i] = pulse_center(i);
		servo_write_pin(i, GPIO_PIN_RESET);
	}
	/* Hold the outputs muted here; main() calls servo_start() after the OLED,
	 * IMU and console are ready. Starting the pulse train earlier lets the
	 * servos see pulses while their own supply is still ramping, which showed
	 * up as an occasional gimbal buzz at power-on. */
	s_paused = 1;
	s_slot = 0;
	__HAL_TIM_SET_COUNTER(&htim13, 0);
	__HAL_TIM_SET_COMPARE(&htim13, TIM_CHANNEL_1, pulse_center(1));
	CLEAR_BIT(htim13.Instance->CR1, TIM_CR1_CEN);
	CLEAR_BIT(htim13.Instance->CCER, TIM_CCER_CC1E);
	__HAL_TIM_CLEAR_FLAG(&htim13, TIM_FLAG_UPDATE | TIM_FLAG_CC1);
}

void servo_start(void)
{
	for (uint8_t i = 0; i < SERVO_COUNT; i++)
		servo_write_pin(i, GPIO_PIN_RESET);
	s_slot = 0;
	s_paused = 0;
	__HAL_TIM_SET_COUNTER(&htim13, 0);
	__HAL_TIM_SET_COMPARE(&htim13, TIM_CHANNEL_1, s_pulse[1]);
	__HAL_TIM_CLEAR_FLAG(&htim13, TIM_FLAG_UPDATE | TIM_FLAG_CC1);
	HAL_TIM_Base_Start_IT(&htim13);
	HAL_TIM_OC_Start_IT(&htim13, TIM_CHANNEL_1);
	RTT_INF("SERVO: scan started at calibrated centers (tilt=%u pan=%u steer=%u us)\n",
		(unsigned)s_pulse[SERVO_IDX_GIMBAL_PITCH],
		(unsigned)s_pulse[SERVO_IDX_GIMBAL_PAN],
		(unsigned)s_pulse[SERVO_IDX_STEERING]);
}

void servo_set_raw_us(uint8_t idx, uint16_t us)
{
	if (idx >= SERVO_COUNT || idx == SERVO_IDX_UNUSED) return;
	if (us < 500u) us = 500u;
	if (us > 2500u) us = 2500u;
	s_pulse[idx] = us;
	s_use_raw[idx] = 1;
}

void servo_clear_raw(uint8_t idx)
{
	if (idx >= SERVO_COUNT) return;
	s_use_raw[idx] = 0;
}

void servo_clear_all_raw(void)
{
	for (uint8_t i = 0; i < SERVO_COUNT; i++) s_use_raw[i] = 0;
}

void servo_pause_outputs(void)
{
	/* Called before a flash erase that stalls the CPU for 1-2 s. Hold all
	 * lines low so no channel is left high across the erase. */
	s_paused = 1;
	for (uint8_t i = 0; i <= 3; i++) servo_write_pin(i, GPIO_PIN_RESET);
}

void servo_resume_outputs(void)
{
	/* Keep the current command / raw pulse rather than forcing center: a
	 * steering or gimbal target requested before SAVE is still the logical
	 * target. Only the first compare is re-armed before the scan restarts. */
	for (uint8_t i = 0; i <= 3; i++) servo_write_pin(i, GPIO_PIN_RESET);
	s_slot = 0;
	__HAL_TIM_SET_COUNTER(&htim13, 0);
	__HAL_TIM_SET_COMPARE(&htim13, TIM_CHANNEL_1, s_pulse[1]);
	__HAL_TIM_CLEAR_FLAG(&htim13, TIM_FLAG_UPDATE | TIM_FLAG_CC1);
	s_paused = 0;
}

void servo_set_pulse_us(uint8_t idx, uint16_t us)
{
	if (idx >= SERVO_COUNT) return;
	/* Raw calibration output wins until the calibration session ends. */
	if (s_use_raw[idx]) return;
	if (us < pulse_min(idx)) us = pulse_min(idx);
	if (us > pulse_max(idx)) us = pulse_max(idx);
	s_pulse[idx] = us;
}

uint16_t servo_get_pulse_us(uint8_t idx)
{
	if (idx >= SERVO_COUNT) return 0;
	return s_pulse[idx];
}

// TIM13 更新中断：结束上一时隙，开启下一路脉冲
void servo_tim13_update_isr(void)
{
	if (s_paused) {
		for (uint8_t i = 0; i <= 3; i++) servo_write_pin(i, GPIO_PIN_RESET);
		return;
	}
	if (s_slot >= 1 && s_slot <= 3)
		servo_write_pin(s_slot, GPIO_PIN_RESET);

	s_slot++;
	if (s_slot > 3)
		s_slot = 1;

	/* Load the compare value before raising the line: if this ISR is preempted
	 * between the two writes the pulse keeps the width of the new slot. If the
	 * update event was serviced so late that the counter already passed the
	 * target width, the compare match would be missed and the pin would stay
	 * high for the whole slot; skip the pulse instead. */
	const uint16_t pulse = s_pulse[s_slot];
	__HAL_TIM_SET_COMPARE(&htim13, TIM_CHANNEL_1, pulse);
	if (__HAL_TIM_GET_COUNTER(&htim13) < pulse)
		servo_write_pin(s_slot, GPIO_PIN_SET);
}

// TIM13 CC1 比较中断：脉宽结束，拉低当前路
void HAL_TIM_OC_DelayElapsedCallback(TIM_HandleTypeDef *htim)
{
	if (htim->Instance == TIM13 &&
	    htim->Channel == HAL_TIM_ACTIVE_CHANNEL_1) {
		if (s_slot >= 1 && s_slot <= 3)
			servo_write_pin(s_slot, GPIO_PIN_RESET);
	}
}
