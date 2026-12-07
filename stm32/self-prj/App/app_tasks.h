#ifndef __APP_TASKS_H__
#define __APP_TASKS_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "FreeRTOS.h"
#include "task.h"

/* ==========================================================================
 * 任务骨架（阶段 1：只跑调度器，业务体逐步填充）
 *
 * 全部任务定义都放在 App/app_tasks.c，**不写进 freertos.c**，
 * 这样 CubeMX 重新生成永远不会覆盖它们。freertos.c 的 USER CODE 段里
 * 只需要一行：app_tasks_create();
 *
 * 任务划分沿用 prj 的 5 任务结构：
 *
 *   名称    周期      优先级              职责
 *   ------  --------  ------------------  ------------------------------------
 *   motor   1 ms      osPriorityHigh      PID + 编码器，实时性最高
 *   imu     4 ms      AboveNormal         IMU 采样 + 姿态解算
 *   cantx   1 ms      Normal              CAN 发送时隙调度
 *   cmd     事件驱动  AboveNormal1        CAN 接收命令分发（ISR 唤醒）
 *   rtt     500 ms    Low                 遥测打印 + 栈水位
 *
 * 优先级设计要点（照搬 prj 的注释）：
 *   - cmd > cantx：控制指令必须能抢占遥测发送
 *   - cmd < motor：cmd 只写 target_speed（约 2µs），
 *     真正的实时 PID 在 motor 任务里做
 * ========================================================================== */

/** 5 个任务句柄，供其他模块唤醒/查询 */
extern TaskHandle_t g_motor_task_handle;
extern TaskHandle_t g_imu_task_handle;
extern TaskHandle_t g_cantx_task_handle;
extern TaskHandle_t g_cmd_task_handle;
extern TaskHandle_t g_rtt_task_handle;

/**
 * 周期遥测开关，默认 0（关）。
 *
 * 为什么默认关：遥测走 console_write 的阻塞式 HAL_UART_Transmit，和命令行
 * 回显抢同一个 USART1。115200 下打一行 128 字节要 11ms，这段时间里
 * HAL_UART_Transmit 被 __HAL_LOCK 占着，shell 的回显字节会被丢掉 ——
 * 表现为打字时随机少字符。标定阶段命令行可用性比自动遥测重要，
 * 需要看曲线时用 `dbg 1` 打开。
 */
extern volatile uint8_t g_telemetry_enable;

/** 创建全部 5 个任务。在 freertos.c 的 USER CODE BEGIN RTOS_THREADS 段调用 */
void app_tasks_create(void);

#ifdef __cplusplus
}
#endif

#endif /* __APP_TASKS_H__ */
