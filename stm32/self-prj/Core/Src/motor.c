#include "motor.h"
#include "tim.h"
#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"
#include <stdlib.h>
#include <math.h>

// TIM1 PWM 周期 (10 kHz @ 168 MHz)
#define PWM_PERIOD			16799
// PWM 占空比限制，保护 SA870 和电机
#define PWM_MAX_DUTY		10079	// 周期的 60% (16799 * 0.6)
#define PWM_MIN_DUTY		840	// 周期的 5% (16799 * 0.05)
#define PWM_OUT_MAX			1000

// 轮速环默认 PID（mm/s）
// 前馈负责主要输出，PID 只修正残差；可通过 RTT kp/ki/kd/kf 调整
#define MOTOR_DEFAULT_KP	4.0f
#define MOTOR_DEFAULT_KI	0.0f
#define MOTOR_GAIN_MAX		100.0f
#define MOTOR_FF_GAIN_MAX	20.0f
#define MOTOR_SPEED_MAX_MMS	2000.0f

static StaticSemaphore_t s_motor_mutex_storage;
static SemaphoreHandle_t s_motor_mutex;

static void motor_enter_critical(void)
{
	if (s_motor_mutex != NULL)
		(void)xSemaphoreTake(s_motor_mutex, portMAX_DELAY);
	else
		taskENTER_CRITICAL();
}

static void motor_exit_critical(void)
{
	if (s_motor_mutex != NULL)
		(void)xSemaphoreGive(s_motor_mutex);
	else
		taskEXIT_CRITICAL();
}
#define MOTOR_DEFAULT_KD	0.01f
#define MOTOR_FF_GAIN		1.24f	// 2026-05-26 标定: pwm=1.235*V-16.8, R²=0.96

// 软斜坡：每 1ms 的变化量（加速 500 mm/s²，减速 1000 mm/s²）
#define MOTOR_RAMP_UP		0.5f
#define MOTOR_RAMP_DOWN		1.0f

#define DT					0.001f	// 1 ms

// --- 静态电机池 ---
static Motor g_motors[MOTOR_COUNT];
/* Fail closed before the RTOS and CAN tasks exist; only a valid release command clears it. */
static volatile uint8_t g_estop_latched = 1u;

// --- 硬件描述表 ---
// SA870 半桥：每个电机两路 PWM，正转 IN1 输出、反转 IN2 输出
static const struct {
	MotorID			id;
	uint32_t		in1_ch;
	uint32_t		in2_ch;
	TIM_HandleTypeDef *htim_enc;
} motor_cfg[MOTOR_COUNT] = {
	{ MOTOR_M1_RB, TIM_CHANNEL_4, TIM_CHANNEL_3, &htim5 },	// U5: IN1=PE14/CH4, IN2=PE13/CH3
	{ MOTOR_M2_LB, TIM_CHANNEL_2, TIM_CHANNEL_1, &htim2 },	// U10: IN1=PE11/CH2, IN2=PE9/CH1
};

// --- 输出到 SA870 ---
// prj 是 1 路 PWM + 2 路 GPIO 定方向（TB6612）；本板 SA870 是 2 路 PWM 半桥，
// 方向由“哪一路出 PWM”决定，所以方向与 PWM 合并为 motor_apply()。
// 正转：IN1 占空比，IN2=0；反转：IN1=0，IN2 占空比；零：两路低占空比
static void motor_apply(const Motor *m)
{
	uint32_t duty = 0;

	if (m->pwm_output != 0) {
		duty = (uint32_t)((int32_t)abs(m->pwm_output) * PWM_PERIOD / PWM_OUT_MAX);
		if (duty > PWM_MAX_DUTY) duty = PWM_MAX_DUTY;
		else if (duty < PWM_MIN_DUTY) duty = PWM_MIN_DUTY;
	}

	if (m->pwm_output > 0) {
		__HAL_TIM_SET_COMPARE(&htim1, m->in1_channel, duty);
		__HAL_TIM_SET_COMPARE(&htim1, m->in2_channel, 0);
	} else if (m->pwm_output < 0) {
		__HAL_TIM_SET_COMPARE(&htim1, m->in1_channel, 0);
		__HAL_TIM_SET_COMPARE(&htim1, m->in2_channel, duty);
	} else {
		/* 8870 H-bridge: IN1=IN2=1 (both inputs high) = brake (short the
		 * windings), which locks the rear wheels at zero target / E-stop.
		 * The old board used TB6612 with the same "short-brake" semantics.
		 * PWM_PERIOD+1 keeps the output high for the whole period (in PWM1
		 * mode CNT < CCR is always true; CCR=PWM_PERIOD would leave a 1-tick
		 * low glitch each period). */
		__HAL_TIM_SET_COMPARE(&htim1, m->in1_channel, PWM_PERIOD + 1);
		__HAL_TIM_SET_COMPARE(&htim1, m->in2_channel, PWM_PERIOD + 1);
	}
}

// --- 公共接口 ---

void motor_control_set_ff_gain(MotorID id, float gain)
{
	if (id >= MOTOR_COUNT || !isfinite(gain)) return;
	if (gain < 0.0f) gain = 0.0f;
	if (gain > MOTOR_FF_GAIN_MAX) gain = MOTOR_FF_GAIN_MAX;
	motor_enter_critical();
	g_motors[id].ff_gain = gain;
	motor_exit_critical();
}

void motor_control_set_pid_params(MotorID id, float kp, float ki, float kd)
{
	if (id >= MOTOR_COUNT || !isfinite(kp) || !isfinite(ki) || !isfinite(kd))
		return;
	if (kp < 0.0f || kp > MOTOR_GAIN_MAX || ki != 0.0f ||
	    kd < 0.0f || kd > MOTOR_GAIN_MAX)
		return;
	motor_enter_critical();
	pid_set_params(&g_motors[id].pid, kp, ki, kd);
	motor_exit_critical();
}

void motor_control_copy_state(MotorID id, Motor *out)
{
	if (id >= MOTOR_COUNT || out == NULL) return;
	motor_enter_critical();
	*out = g_motors[id];
	motor_exit_critical();
}

Motor* motor_get(MotorID id)
{
	if (id >= MOTOR_COUNT) return NULL;
	return &g_motors[id];
}

void motor_control_set_target(MotorID id, int16_t speed_mms)
{
	if (id >= MOTOR_COUNT) return;
	if (g_estop_latched) speed_mms = 0;
	if (speed_mms > MOTOR_SPEED_MAX_MMS) speed_mms = (int16_t)MOTOR_SPEED_MAX_MMS;
	if (speed_mms < -MOTOR_SPEED_MAX_MMS) speed_mms = (int16_t)-MOTOR_SPEED_MAX_MMS;
	motor_enter_critical();
	Motor *m = &g_motors[id];
	if (g_estop_latched) {
		m->target_speed = 0;
		m->pending_target = 0;
		motor_exit_critical();
		return;
	}

	// 换向：先以斜坡降至零并禁用 PWM，再响应新方向
	if (speed_mms != 0 && m->ramp_target != 0.0f &&
		(speed_mms > 0) != (m->ramp_target > 0.0f)) {
		m->pending_target = speed_mms;
		m->target_speed = 0;  // trigger controlled deceleration
		motor_exit_critical();
		return;
	}

	m->target_speed = speed_mms;
	m->pending_target = 0;
	if (speed_mms != 0)
		m->stopped = 0;
	motor_exit_critical();
}

void motor_control_mutex_init(void)
{
	if (s_motor_mutex == NULL)
		s_motor_mutex = xSemaphoreCreateMutexStatic(&s_motor_mutex_storage);
}

void motor_control_init(void)
{
	// 启动 TIM1 的四路 PWM（M1: CH4/CH3，M2: CH2/CH1）
	HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
	HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
	HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);
	HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4);

	for (int i = 0; i < MOTOR_COUNT; i++) {
		Motor *m = &g_motors[i];
		m->id			= motor_cfg[i].id;
		m->in1_channel	= motor_cfg[i].in1_ch;
		m->in2_channel	= motor_cfg[i].in2_ch;
		m->target_speed = 0;
		m->ramp_target	= 0.0f;
		m->actual_speed = 0;
		m->pwm_output	= 0;
		m->ff_gain		= MOTOR_FF_GAIN;
		m->pending_target = 0;
		m->stopped		= 1;

		encoder_init(&m->encoder, motor_cfg[i].htim_enc);
		pid_init(&m->pid, MOTOR_DEFAULT_KP, MOTOR_DEFAULT_KI, MOTOR_DEFAULT_KD);

		motor_apply(m);
	}
}

void motor_control_update(void)
{
	/* Called from the motor-control task, not an ISR. Use the mutex-backed
	 * state guard so computation never masks timer/CAN interrupts for a full
	 * PID pass. */
	motor_enter_critical();
	if (g_estop_latched) {
		for (int i = 0; i < MOTOR_COUNT; i++) {
			encoder_update(&g_motors[i].encoder);
			g_motors[i].actual_speed = (int16_t)g_motors[i].encoder.wheel_speed;
			g_motors[i].target_speed = 0;
			g_motors[i].pending_target = 0;
			g_motors[i].ramp_target = 0.0f;
			g_motors[i].pwm_output = 0;
			g_motors[i].stopped = 1;
			motor_apply(&g_motors[i]);
		}
		motor_exit_critical();
		return;
	}

	for (int i = 0; i < MOTOR_COUNT; i++) {
		Motor *m = &g_motors[i];

		// 1. 读编码器
		encoder_update(&m->encoder);
		m->actual_speed = (int16_t)m->encoder.wheel_speed;

		// 2. 软斜坡：ramp_target 按限定速率逼近 target_speed
		float target_f = (float)m->target_speed;
		if (m->ramp_target < target_f) {
			m->ramp_target += MOTOR_RAMP_UP;
			if (m->ramp_target > target_f) m->ramp_target = target_f;
		} else if (m->ramp_target > target_f) {
			m->ramp_target -= MOTOR_RAMP_DOWN;
			if (m->ramp_target < target_f) m->ramp_target = target_f;
		}

		// 3. 完全停止（target=0, ramp=0）：禁用驱动输出并保持
		if (m->target_speed == 0 && m->ramp_target == 0.0f) {
			if (!m->stopped) {
				pid_reset(&m->pid);
				m->pwm_output = 0;
				m->stopped = 1;
			}
			// 若有换向请求，现在应用暂存目标
			if (m->pending_target != 0) {
				m->target_speed = m->pending_target;
				m->pending_target = 0;
				m->stopped = 0;	// 重新启用 PID
				// 继续走下面的 PID 分支
			} else {
				motor_apply(m);
				continue;
			}
		}

		m->stopped = 0;

		// 4. 前馈 + PID 修正
		float ff = m->ramp_target * m->ff_gain;
		float pid_out = pid_update(&m->pid, m->ramp_target,
								   (float)m->actual_speed, DT);
		int32_t out = (int32_t)(ff + pid_out);
		if (out > PWM_OUT_MAX) out = PWM_OUT_MAX;
		if (out < -PWM_OUT_MAX) out = -PWM_OUT_MAX;
		m->pwm_output = out;

		// 5. 输出
		motor_apply(m);
	}
	motor_exit_critical();
}

void motor_control_stop(MotorID id)
{
	motor_control_set_target(id, 0);
}

void motor_control_stop_all(void)
{
	for (int i = 0; i < MOTOR_COUNT; i++) {
		motor_control_stop((MotorID)i);
	}
}

void motor_control_latch_estop(void)
{
	motor_enter_critical();
	g_estop_latched = 1;
	for (int i = 0; i < MOTOR_COUNT; i++) {
		g_motors[i].target_speed = 0;
		g_motors[i].pending_target = 0;
		g_motors[i].ramp_target = 0.0f;
		g_motors[i].pwm_output = 0;
		g_motors[i].stopped = 1;
		pid_reset(&g_motors[i].pid);
		motor_apply(&g_motors[i]);
	}
	motor_exit_critical();
}

void motor_control_release_estop(void)
{
	motor_enter_critical();
	for (int i = 0; i < MOTOR_COUNT; i++) pid_reset(&g_motors[i].pid);
	g_estop_latched = 0;
	motor_exit_critical();
}
