/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for freertos applications
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "motor.h"
#include "imu.h"
#include "can_protocol.h"
#include "rtt_console.h"
#include "rtt_debug.h"
#include "oled.h"
#include "ackermann.h"
#include "gimbal.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */

// CAN RX ISR 用这个句柄唤醒命令分发任务（定义在 can_protocol.c）
extern TaskHandle_t g_cmd_task_handle;

/* USER CODE END Variables */
/* Definitions for motorTask */
osThreadId_t motorTaskHandle;
const osThreadAttr_t motorTask_attributes = {
  .name = "motorTask",
  .stack_size = 192 * 4,
  .priority = (osPriority_t) osPriorityHigh,
};
/* Definitions for imuTask */
osThreadId_t imuTaskHandle;
const osThreadAttr_t imuTask_attributes = {
  .name = "imuTask",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityAboveNormal,
};
/* Definitions for cantxTask */
osThreadId_t cantxTaskHandle;
const osThreadAttr_t cantxTask_attributes = {
  .name = "cantxTask",
  .stack_size = 384 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for cmdTask */
osThreadId_t cmdTaskHandle;
const osThreadAttr_t cmdTask_attributes = {
  .name = "cmdTask",
  /* RTT console commands run sscanf/printf on this stack; measured water-mark
   * dropped to 6 words at 256*4 while parsing a usage error. */
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityAboveNormal1,
};
/* Definitions for rttTask */
osThreadId_t rttTaskHandle;
const osThreadAttr_t rttTask_attributes = {
  .name = "rttTask",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityLow,
};
/* Definitions for imu_mutex */
osMutexId_t imu_mutexHandle;
const osMutexAttr_t imu_mutex_attributes = {
  .name = "imu_mutex"
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */

/* USER CODE END FunctionPrototypes */

void vMotorControlTask(void *argument);
void vIMUAcquireTask(void *argument);
void vCANTxSchedulerTask(void *argument);
void vCommandDispatchTask(void *argument);
void vRTTTelemetryTask(void *argument);

void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/* Hook prototypes */
void configureTimerForRunTimeStats(void);
unsigned long getRunTimeCounterValue(void);
void vApplicationStackOverflowHook(xTaskHandle xTask, char *pcTaskName);
void vApplicationMallocFailedHook(void);

/* Retained for post-mortem inspection via J-Link/GDB after a hook spin. */
volatile uint8_t g_rtos_fault_code;      /* 1=stack overflow, 2=malloc failed */
volatile char g_rtos_fault_task[16];

/* USER CODE BEGIN 1 */
/* Functions needed when configGENERATE_RUN_TIME_STATS is on.
 * DWT->CYCCNT is a 32-bit core-cycle counter and wraps every 25.57 s at
 * 168 MHz. The old code divided it by 168 and returned microseconds; when
 * the raw counter wrapped, FreeRTOS saw total < switched-in and dropped the
 * interval while task counters kept accumulating, producing bogus >100%
 * percentages. Extend the counter in software and expose CYCCNT >> 14
 * (~10.25 kHz, >10x tick, 32-bit wrap after ~4.85 days) so statistics stay
 * consistent across the raw cycle-counter wrap. */
static uint32_t s_rt_last_cyc;
static uint64_t s_rt_cyc_accum;

void configureTimerForRunTimeStats(void)
{
	CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
	DWT->CYCCNT = 0;
	DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
	s_rt_last_cyc = 0;
	s_rt_cyc_accum = 0;
}

unsigned long getRunTimeCounterValue(void)
{
	uint32_t now = DWT->CYCCNT;
	s_rt_cyc_accum += (uint32_t)(now - s_rt_last_cyc);
	s_rt_last_cyc = now;
	return (unsigned long)(s_rt_cyc_accum >> 14);
}
/* USER CODE END 1 */

/* USER CODE BEGIN 4 */
void vApplicationStackOverflowHook(xTaskHandle xTask, char *pcTaskName)
{
   /* Run time stack overflow checking is performed if
   configCHECK_FOR_STACK_OVERFLOW is defined to 1 or 2. This hook function is
   called if a stack overflow is detected. */
   int i;
   (void)xTask;
   g_rtos_fault_code = 1;
   for (i = 0; i < (int)(sizeof(g_rtos_fault_task) - 1u); i++) {
      char c = (pcTaskName != NULL) ? pcTaskName[i] : '\0';
      g_rtos_fault_task[i] = c;
      if (c == '\0')
         break;
   }
   g_rtos_fault_task[sizeof(g_rtos_fault_task) - 1u] = '\0';
   /* Keep the hook's stack use minimal: the overflowing task's stack is the
    * one that just failed its check. */
   SEGGER_RTT_WriteString(0, "\r\n[FATAL] stack overflow task=");
   SEGGER_RTT_WriteString(0, (const char *)g_rtos_fault_task);
   SEGGER_RTT_WriteString(0, "\r\n");
   taskDISABLE_INTERRUPTS();
   for (;;) {}
}
/* USER CODE END 4 */

/* USER CODE BEGIN 5 */
void vApplicationMallocFailedHook(void)
{
   /* vApplicationMallocFailedHook() will only be called if
   configUSE_MALLOC_FAILED_HOOK is set to 1 in FreeRTOSConfig.h. It is a hook
   function that will get called if a call to pvPortMalloc() fails. */
   g_rtos_fault_code = 2;
   g_rtos_fault_task[0] = '\0';
   RTT_ERR("[FATAL] malloc failed, heap free=%lu min=%lu\n",
           (unsigned long)xPortGetFreeHeapSize(),
           (unsigned long)xPortGetMinimumEverFreeHeapSize());
   taskDISABLE_INTERRUPTS();
   for (;;) {}
}
/* USER CODE END 5 */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */
  motor_control_mutex_init();
  /* USER CODE END Init */
  /* Create the mutex(es) */
  /* creation of imu_mutex */
  imu_mutexHandle = osMutexNew(&imu_mutex_attributes);

  /* USER CODE BEGIN RTOS_MUTEX */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of motorTask */
  motorTaskHandle = osThreadNew(vMotorControlTask, NULL, &motorTask_attributes);

  /* creation of imuTask */
  imuTaskHandle = osThreadNew(vIMUAcquireTask, NULL, &imuTask_attributes);

  /* creation of cantxTask */
  cantxTaskHandle = osThreadNew(vCANTxSchedulerTask, NULL, &cantxTask_attributes);

  /* creation of cmdTask */
  cmdTaskHandle = osThreadNew(vCommandDispatchTask, NULL, &cmdTask_attributes);

  /* creation of rttTask */
  rttTaskHandle = osThreadNew(vRTTTelemetryTask, NULL, &rttTask_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* USER CODE END RTOS_EVENTS */

}

/* USER CODE BEGIN Header_vMotorControlTask */
/**
  * @brief  Function implementing the motorTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_vMotorControlTask */
void vMotorControlTask(void *argument)
{
  /* USER CODE BEGIN vMotorControlTask */
	// [1kHz] 电机 PID + 编码器；20ms 慢环跑阿克曼转向 + 云台反馈
	TickType_t xLastWakeTime;
	uint8_t cnt_20ms = 0;
	(void)argument;

	xLastWakeTime = xTaskGetTickCount();
	RTT_INF("[TASK] motor started, prio=%lu\n",
		(unsigned long)osPriorityHigh);

	for (;;) {
		motor_control_update();

		// 20ms 慢环：阿克曼转向 + 云台反馈
		if (++cnt_20ms >= 20) {
			cnt_20ms = 0;
			ackermann_update();
			gimbal_update();
		}

		vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(1));
	}
  /* USER CODE END vMotorControlTask */
}

/* USER CODE BEGIN Header_vIMUAcquireTask */
/**
* @brief Function implementing the imuTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_vIMUAcquireTask */
void vIMUAcquireTask(void *argument)
{
  /* USER CODE BEGIN vIMUAcquireTask */
	// [250Hz] QMI8658 accel + gyro；读取在锁外，只有写 g_imu_data 的几微秒持锁。
	// 车体坐标：X=车头，Y=车左，Z=车顶（ROS REP-103）
#define IMU_FWD_AXIS      1
#define IMU_FWD_SIGN      (-1)
#define IMU_LEFT_AXIS     0
#define IMU_LEFT_SIGN     (+1)
#define IMU_UP_AXIS       2
#define IMU_UP_SIGN       (+1)

	TickType_t xLastWakeTime;
	(void)argument;

	xLastWakeTime = xTaskGetTickCount();
	RTT_INF("[TASK] imu started, prio=%lu\n",
		(unsigned long)osPriorityAboveNormal);

	for (;;) {
		if (g_imu_ready) {
			ImuRaw6Axis raw;
			if (imu_read_6axis(&raw) == 0) {
				// 先按芯片轴减零偏，再做方向/重排；改朝向只改 IMU_*_AXIS/SIGN
				osMutexAcquire(imu_mutexHandle, osWaitForever);

				g_imu_data.accel[0] = IMU_FWD_SIGN  * raw.accel[IMU_FWD_AXIS];
				g_imu_data.accel[1] = IMU_LEFT_SIGN * raw.accel[IMU_LEFT_AXIS];
				g_imu_data.accel[2] = IMU_UP_SIGN   * raw.accel[IMU_UP_AXIS];

				g_imu_data.gyro[0] = IMU_FWD_SIGN
					* (raw.gyro[IMU_FWD_AXIS] - g_gyro_bias[IMU_FWD_AXIS]);
				g_imu_data.gyro[1] = IMU_LEFT_SIGN
					* (raw.gyro[IMU_LEFT_AXIS] - g_gyro_bias[IMU_LEFT_AXIS]);
				g_imu_data.gyro[2] = IMU_UP_SIGN
					* (raw.gyro[IMU_UP_AXIS] - g_gyro_bias[IMU_UP_AXIS]);

				g_imu_data.temp = raw.temp;
				g_imu_data.temp_centi_c = raw.temp_centi_c;
				osMutexRelease(imu_mutexHandle);
			} else {
				/* A failed blocking read outruns the 4 ms period. Re-anchor so
				 * recovery does not spin through catch-up iterations. */
				xLastWakeTime = xTaskGetTickCount();
			}
		}
		vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(4));
	}
  /* USER CODE END vIMUAcquireTask */
}

/* USER CODE BEGIN Header_vCANTxSchedulerTask */
/**
* @brief Function implementing the cantxTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_vCANTxSchedulerTask */
void vCANTxSchedulerTask(void *argument)
{
  /* USER CODE BEGIN vCANTxSchedulerTask */
	/* Protocol cadence: 0x201 125Hz, 0x202 10Hz, 0x203/204 250Hz, 0x205 1Hz. */
	TickType_t xLastWakeTime = xTaskGetTickCount();
	uint32_t last_speed = HAL_GetTick();
	uint32_t last_pwm = last_speed;
	uint32_t last_imu = last_speed;
	uint32_t last_status = last_speed;
	static uint8_t speed_seq, pwm_seq, accel_seq;
	uint8_t buf[8];
	(void)argument;
	RTT_INF("[TASK] cantx started, prio=%lu\n", (unsigned long)osPriorityNormal);

	for (;;) {
		uint32_t now = HAL_GetTick();
		Motor right, left;
		motor_control_copy_state(MOTOR_M1_RB, &right);
		motor_control_copy_state(MOTOR_M2_LB, &left);

		if ((uint32_t)(now - last_speed) >= 8u) {
			last_speed = now;
			put_i16(&buf[0], left.actual_speed);
			put_i16(&buf[2], right.actual_speed);
			buf[4] = speed_seq++;
			can_send_frame(CAN_ID_MOTOR_SPEED, buf, 5);
		}
		if ((uint32_t)(now - last_pwm) >= 100u) {
			last_pwm = now;
			put_i16(&buf[0], (int16_t)left.pwm_output);
			put_i16(&buf[2], (int16_t)right.pwm_output);
			buf[4] = pwm_seq++;
			can_send_frame(CAN_ID_MOTOR_PWM, buf, 5);
		}
		if ((uint32_t)(now - last_imu) >= 4u) {
			last_imu = now;
			if (g_imu_ready) {
				ImuData snap;
				osMutexAcquire(imu_mutexHandle, osWaitForever);
				snap = g_imu_data;
				osMutexRelease(imu_mutexHandle);
				put_i16(&buf[0], snap.accel[0]);
				put_i16(&buf[2], snap.accel[1]);
				put_i16(&buf[4], snap.accel[2]);
				buf[6] = accel_seq++;
				can_send_frame(CAN_ID_IMU_ACCEL, buf, 7);
				put_i16(&buf[0], snap.gyro[0]);
				put_i16(&buf[2], snap.gyro[1]);
				put_i16(&buf[4], snap.gyro[2]);
				put_i16(&buf[6], snap.temp_centi_c);
				can_send_frame(CAN_ID_IMU_GYRO_TEMP, buf, 8);
			}
		}
		if ((uint32_t)(now - last_status) >= 1000u) {
			/* Status is the only frame the host needs to arm/release E-stop:
			 * retry on the next loop instead of dropping a full second when all
			 * TX mailboxes are busy with telemetry. */
			if (can_send_sys_status() == 0)
				last_status = now;
		}
		vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(1));
	}
  /* USER CODE END vCANTxSchedulerTask */
}

/* USER CODE BEGIN Header_vCommandDispatchTask */
/**
* @brief Function implementing the cmdTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_vCommandDispatchTask */
void vCommandDispatchTask(void *argument)
{
  /* USER CODE BEGIN vCommandDispatchTask */
	/* Poll periodically so RTT input and the velocity watchdog run without CAN RX. */
	static uint8_t can_started;
	(void)argument;

	g_cmd_task_handle = xTaskGetCurrentTaskHandle();

	RTT_INF("[TASK] cmd started, prio=%lu\n",
		(unsigned long)osPriorityAboveNormal1);

	for (;;) {
		if (!can_started) {
			const int init_rc = can_protocol_init();
			if (init_rc != 0) {
				RTT_ERR("CAN init failed; E-stop remains latched\n");
				vTaskDelay(pdMS_TO_TICKS(500));
				continue;
			}
			if (can_protocol_start_rx() != 0) {
				RTT_ERR("CAN RX start failed; E-stop remains latched\n");
				vTaskDelay(pdMS_TO_TICKS(500));
				continue;
			}
			can_started = 1;
		}
		/* Wait up to 5 ms for CAN RX/console work; a pending frame wakes us
		 * immediately. Do not also call vTaskDelayUntil with a stale wake
		 * time: the two delay sources confuse the schedule. */
		(void)ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(5));
		can_command_process();
		can_command_watchdog_process();
		rtt_console_poll();
		rtt_scope_output();
	}
  /* USER CODE END vCommandDispatchTask */
}

/* USER CODE BEGIN Header_vRTTTelemetryTask */
/**
* @brief Function implementing the rttTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_vRTTTelemetryTask */
void vRTTTelemetryTask(void *argument)
{
  /* USER CODE BEGIN vRTTTelemetryTask */
	// [2Hz] RTT 遥测：栈高水位、运行时统计、电机/IMU 遥测、OLED 刷新
	(void)argument;

	RTT_INF("[TASK] rtt started, prio=%lu\n",
		(unsigned long)osPriorityLow);

	for (;;) {
		vTaskDelay(pdMS_TO_TICKS(500));

		{
			const unsigned long hw_motor = (unsigned long)uxTaskGetStackHighWaterMark(motorTaskHandle);
			const unsigned long hw_imu   = (unsigned long)uxTaskGetStackHighWaterMark(imuTaskHandle);
			const unsigned long hw_cantx = (unsigned long)uxTaskGetStackHighWaterMark(cantxTaskHandle);
			const unsigned long hw_cmd   = (unsigned long)uxTaskGetStackHighWaterMark(cmdTaskHandle);
			const unsigned long hw_rtt   = (unsigned long)uxTaskGetStackHighWaterMark(rttTaskHandle);

			RTT_INF("=== STACK (free words) ===\n");
			RTT_INF("  motor %5lu  imu %5lu  cantx %5lu  cmd %5lu  rtt %5lu\n",
				hw_motor, hw_imu, hw_cantx, hw_cmd, hw_rtt);
			if (hw_motor < 64ul || hw_imu < 64ul || hw_cantx < 64ul ||
			    hw_cmd < 64ul || hw_rtt < 64ul)
				RTT_ERR("[STACK] LOW watermark: motor=%lu imu=%lu cantx=%lu cmd=%lu rtt=%lu\n",
					hw_motor, hw_imu, hw_cantx, hw_cmd, hw_rtt);
			RTT_INF("=== HEAP (bytes) ===\n  free %5lu  min %5lu\n",
				(unsigned long)xPortGetFreeHeapSize(),
				(unsigned long)xPortGetMinimumEverFreeHeapSize());
		}

		{
			static char rt_buf[512];
			vTaskGetRunTimeStats(rt_buf);
			RTT_INF("=== RUNTIME (CYCCNT>>14 ticks) ===\n%s", rt_buf);
		}
		rtt_telemetry_output();
		/* OLED at 1 Hz (was every 500 ms loop): avoids constant repaint. */
		static uint8_t oled_div;
		if (++oled_div >= 2u) {
			oled_div = 0;
			oled_update();
		}
	}
  /* USER CODE END vRTTTelemetryTask */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

/* USER CODE END Application */

