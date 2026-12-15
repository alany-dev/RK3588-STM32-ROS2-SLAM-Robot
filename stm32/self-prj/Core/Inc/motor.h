#ifndef __MOTOR_H__
#define __MOTOR_H__

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include "main.h"
#include "pid.h"
#include "encoder.h"
#include "motor_protocol.h"

// --- 电机 ID ---
// 本车只有两个后驱电机：M1 右后（U5），M2 左后（U10）
typedef enum {
	MOTOR_M1_RB = 0,	// Right Back
	MOTOR_M2_LB,		// Left Back
	MOTOR_COUNT
} MotorID;

// --- 单个电机描述 ---
typedef struct {
	MotorID			 id;
	uint32_t		 in1_channel;	// SA870 IN1 对应 TIM1 通道
	uint32_t		 in2_channel;	// SA870 IN2 对应 TIM1 通道
	Encoder			 encoder;
	PID				 pid;
	int16_t			 target_speed;	// mm/s — 上位机最终目标
	float			 ramp_target;	// mm/s — 斜坡后的 PID 给定
	int16_t			 actual_speed;	// mm/s
	int32_t			 pwm_output;	// [-1000, 1000]
	float			 ff_gain;		// 前馈增益 (pwm_out per mm/s)
	int16_t			 pending_target; // 换向时暂存的目标
	uint8_t			 stopped;		// 1 = 完全停止，跳过 PID
} Motor;

// --- 公共接口 ---
void	motor_control_init(void);
void	motor_control_mutex_init(void); // call after osKernelInitialize, before task creation
void	motor_control_update(void);					 // 1 kHz 调用
void	motor_control_set_target(MotorID id, int16_t speed_mms);
void	motor_control_set_ff_gain(MotorID id, float gain);
void	motor_control_stop(MotorID id);
void	motor_control_stop_all(void);
void	motor_control_latch_estop(void);
void	motor_control_release_estop(void);
Motor*	motor_get(MotorID id); // legacy pointer; do not retain across task boundaries
void	motor_control_copy_state(MotorID id, Motor *out);
void	motor_control_set_pid_params(MotorID id, float kp, float ki, float kd);

#ifdef __cplusplus
}
#endif

#endif /* __MOTOR_H__ */
