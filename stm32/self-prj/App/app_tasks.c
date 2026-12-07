#include "app_tasks.h"
#include "console.h"
#include "motor.h"
#include "can_protocol.h"
#include "imu.h"
#include "ackermann.h"
#include "gimbal.h"
#include "battery.h"
#include "oled.h"
#include "shell.h"
#include "cmsis_os.h"

/* ==========================================================================
 * 任务骨架 —— 阶段 1
 *
 * 本阶段只验证「调度器 + 时基 + 运行时统计」这条地基，任务体全部是空转 +
 * 心跳计数。后续阶段逐个替换成真实业务：
 *
 *   阶段 2  motor  → motor_control_update() + encoder_update()
 *   阶段 3  cmd    → can_command_process()
 *   阶段 4  imu    → imu_read_6axis() + madgwick_update()
 *   阶段 5  （新增）舵机任务或并入 cantx
 *   阶段 6  （新增）阿克曼运动学
 * ========================================================================== */

TaskHandle_t g_motor_task_handle = NULL;
TaskHandle_t g_imu_task_handle   = NULL;
TaskHandle_t g_cantx_task_handle = NULL;
TaskHandle_t g_cmd_task_handle   = NULL;
TaskHandle_t g_rtt_task_handle   = NULL;

/* 周期遥测开关，默认关。原因见 app_tasks.h 的注释。 */
volatile uint8_t g_telemetry_enable = 0u;

/* ---------------------------------------------------------------------------
 * 心跳计数器：每阶段验证用，串口打印能看出任务在跑
 * ------------------------------------------------------------------------- */
static volatile uint32_t s_motor_ticks;
static volatile uint32_t s_imu_ticks;
static volatile uint32_t s_cantx_ticks;
static volatile uint32_t s_cmd_wakes;
static volatile uint32_t s_rtt_ticks;

/* ---------------------------------------------------------------------------
 * [1kHz] 电机 PID + 编码器
 *
 * vTaskDelayUntil 提供精确 1ms 周期。168MHz Cortex-M4 上 PID 计算约 20µs，
 * 本任务占用 < 2% CPU，其余时间阻塞。
 * ------------------------------------------------------------------------- */
static void vMotorControlTask(void *argument)
{
    TickType_t xLastWakeTime = xTaskGetTickCount();
    (void)argument;

    /* 20ms 分频计数器：舵机/云台/转向的脉宽更新只需要 50Hz，
     * 挂在高优先级 1kHz 任务里做分频，比单开一个低优先级任务更省 RAM 也更好控。 */
    uint8_t ctrl_div = 0;

    console_printf("[TASK] motor started\r\n");

    for (;;) {
        motor_control_update();

        if (++ctrl_div >= 20u) {
            ctrl_div = 0;
            ackermann_update();
            gimbal_update();
        }

        s_motor_ticks++;
        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(1));
    }
}

/* ---------------------------------------------------------------------------
 * [250Hz] IMU 采样
 * ------------------------------------------------------------------------- */
static void vIMUAcquireTask(void *argument)
{
    TickType_t xLastWakeTime = xTaskGetTickCount();
    (void)argument;

    console_printf("[TASK] imu started\r\n");

    for (;;) {
        imu_task_step();
        s_imu_ticks++;
        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(4));
    }
}

/* ---------------------------------------------------------------------------
 * [1kHz] CAN 发送时隙调度
 *
 * 8 槽轮转，每槽 1ms（整周期 8ms）：
 *   0: 0x201 轮速      125 Hz
 *   1: 0x202 PWM        10 Hz
 *   2,6: 0x203 加速度   250 Hz
 *   3,7: 0x204 陀螺     250 Hz
 *   4: 0x205 磁力+温度   20 Hz
 *   5: 0x206 系统状态     1 Hz
 * ------------------------------------------------------------------------- */
static void vCANTxSchedulerTask(void *argument)
{
    TickType_t xLastWakeTime = xTaskGetTickCount();
    (void)argument;

    uint8_t slot = 0;
    uint8_t cnt_slot1 = 0;      /* 0x202 分频 */
    uint8_t cnt_slot4 = 0;      /* 0x205 分频 */
    uint8_t cnt_slot5 = 0;      /* 0x206 分频 */
    uint8_t cnt_slot7 = 0;      /* 0x207 分频 */

    console_printf("[TASK] cantx started\r\n");

    for (;;) {
        switch (slot) {
        case 0:
            (void)can_send_motor_speed();       /* 125 Hz */
            break;
        case 1:
            /* 10 Hz：每 12.5 个 8ms 周期发一次，取 12 */
            if (++cnt_slot1 >= 12u) { cnt_slot1 = 0; (void)can_send_motor_pwm(); }
            break;
        case 2:
        case 6:
            (void)can_send_imu_accel();     /* 250 Hz */
            break;
        case 3:
            (void)can_send_imu_gyro();      /* 250 Hz */
            break;
        case 4:
            /* 0x205 磁力+温度 20 Hz：本板无磁力计，只发温度 */
            if (++cnt_slot4 >= 50u) { cnt_slot4 = 0; (void)can_send_imu_temp(); }
            break;
        case 5:
            /* 0x206 系统状态 1 Hz：每 125 个周期。
             * 电池读数就在发帧前更新 —— 2 次 480-cycle 转换约 46µs，
             * 放在这个 1Hz 槽里阻塞一下完全可以接受。 */
            if (++cnt_slot5 >= 125u) {
                cnt_slot5 = 0;
                battery_update();
                (void)can_send_sys_status();
            }
            break;
        case 7:
            /* 0x207 舵机反馈 50 Hz：每 20 个周期 */
            if (++cnt_slot7 >= 20u) { cnt_slot7 = 0; (void)can_send_actuator_fb(); }
            break;
        default:
            break;
        }
        slot = (uint8_t)((slot + 1u) & 7u);

        s_cantx_ticks++;
        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(1));
    }
}

/* ---------------------------------------------------------------------------
 * 事件驱动：CAN 接收命令分发
 *
 * 阻塞在 ulTaskNotifyTake()，由 CAN RX 中断通过 vTaskNotifyGiveFromISR()
 * 唤醒。每次醒来把环形缓冲排空。
 * ------------------------------------------------------------------------- */
static void vCommandDispatchTask(void *argument)
{
    (void)argument;

    console_printf("[TASK] cmd started\r\n");

    for (;;) {
        /* 等 CAN ISR 通知（消费掉通知计数） */
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        s_cmd_wakes++;

        can_command_process();
    }
}

/* ---------------------------------------------------------------------------
 * [2Hz] 遥测打印
 *
 * 最低优先级：系统忙时自然跳过。打印各任务栈水位和 CPU 占用。
 * ------------------------------------------------------------------------- */
static void vRTTTelemetryTask(void *argument)
{
    (void)argument;

    console_printf("[TASK] rtt started\r\n");

    for (;;) {
        /* 注意：舵机缓动由 TIM13 中断里的 pwm_servo_duty_compare() 每 20ms 推进，
         * 不需要任何任务参与。ackermann_update() / gimbal_update() 只负责
         * "把当前角度换算成脉宽下发"，已在 motor 任务的 20ms 分频里调用，
         * 这里不能重复调 —— 重复调用会让 pwm_servo_set_position() 反复置
         * duty_changed，把缓动打断成指数逼近。 */
        vTaskDelay(pdMS_TO_TICKS(20));
        s_rtt_ticks++;

#if (configGENERATE_RUN_TIME_STATS == 1)
        /* 每 500ms 打印一次遥测。默认关闭，见 app_tasks.h 里 g_telemetry_enable
         * 的说明 —— 它和命令行回显抢同一个 USART1。 */
        if (g_telemetry_enable && (s_rtt_ticks % 25u) == 0u) {
            console_printf("=== TICK === motor=%lu imu=%lu cantx=%lu cmd=%lu rtt=%lu\r\n",
                           (unsigned long)s_motor_ticks,
                           (unsigned long)s_imu_ticks,
                           (unsigned long)s_cantx_ticks,
                           (unsigned long)s_cmd_wakes,
                           (unsigned long)s_rtt_ticks);

            const Ackermann *ak = ackermann_get();
            const Gimbal *gb = gimbal_get();
            console_printf("=== ACK === v=%.1f w=%.2f steer=%.1f pan=%.1f tilt=%.1f\r\n",
                           (double)ak->v_mms, (double)ak->omega_rads,
                           (double)(ak->steer_rad * 57.2957795f),
                           (double)gb->pan_deg, (double)gb->tilt_deg);

            console_printf("=== STACK === motor=%u imu=%u cantx=%u cmd=%u rtt=%u\r\n",
                           (unsigned)uxTaskGetStackHighWaterMark(g_motor_task_handle),
                           (unsigned)uxTaskGetStackHighWaterMark(g_imu_task_handle),
                           (unsigned)uxTaskGetStackHighWaterMark(g_cantx_task_handle),
                           (unsigned)uxTaskGetStackHighWaterMark(g_cmd_task_handle),
                           (unsigned)uxTaskGetStackHighWaterMark(g_rtt_task_handle));

            static char rt_buf[384];
            vTaskGetRunTimeStats(rt_buf);
            console_printf("=== RUNTIME ===\r\n%s", rt_buf);
        }
#endif
    }
}

/* ---------------------------------------------------------------------------
 * 任务创建
 *
 * CMSIS-RTOS2 的 osThreadAttr_t.stack_size 单位是**字节**（不是字）。
 * 数值沿用 prj 的实测配置。
 * ------------------------------------------------------------------------- */
void app_tasks_create(void)
{
    const osThreadAttr_t motor_attr = {
        .name       = "motor",
        .stack_size = 768,
        .priority   = osPriorityHigh,
    };
    const osThreadAttr_t imu_attr = {
        .name       = "imu",
        .stack_size = 1024,
        .priority   = osPriorityAboveNormal,
    };
    const osThreadAttr_t cantx_attr = {
        .name       = "cantx",
        .stack_size = 768,
        .priority   = osPriorityNormal,
    };
    const osThreadAttr_t cmd_attr = {
        .name       = "cmd",
        .stack_size = 1024,
        .priority   = osPriorityAboveNormal1,
    };
    const osThreadAttr_t rtt_attr = {
        .name       = "rtt",
        .stack_size = 768,
        .priority   = osPriorityLow,
    };

    g_motor_task_handle = osThreadNew(vMotorControlTask,   NULL, &motor_attr);
    g_imu_task_handle   = osThreadNew(vIMUAcquireTask,     NULL, &imu_attr);
    g_cantx_task_handle = osThreadNew(vCANTxSchedulerTask, NULL, &cantx_attr);
    g_cmd_task_handle   = osThreadNew(vCommandDispatchTask, NULL, &cmd_attr);
    g_rtt_task_handle   = osThreadNew(vRTTTelemetryTask,   NULL, &rtt_attr);

    /* 命令行放在最后创建：此时 5 个任务都已建好，USART1 的 ISR 首次触发时
     * s_shell_task 已经非空，不会出现"通知空句柄"的启动窗口。 */
    shell_init();

    /* OLED 任务：5Hz 刷新，osPriorityLow。放最后 —— 它只读各模块的 getter，
     * 不参与控制，晚启动一帧没有影响。 */
    oled_task_start();
}
