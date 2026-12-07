#ifndef __CAN_PROTOCOL_H__
#define __CAN_PROTOCOL_H__

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include "main.h"
#include "can.h"

/* ==========================================================================
 * CAN 帧编解码 + 环形缓冲接收分发
 *
 * 架构
 * ----
 *   TX:  cantx 任务(1kHz 时隙) → can_send_xxx() → HAL_CAN_AddTxMessage()
 *   RX:  CAN1_RX0_IRQ → HAL_CAN_IRQHandler()
 *        → HAL_CAN_RxFifo0MsgPendingCallback() → 环形缓冲 push（ISR，<5µs）
 *        → can_command_process() → pop → 分发（cmd 任务）
 *
 * 环形缓冲把 ISR 和任务解耦：ISR 只做"从硬件 FIFO 拷到软件缓冲"，
 * 解码和动作在任务上下文完成。
 *
 * 与 prj 的差异
 * -------------
 *   - 只有 M1/M2 两台电机（阿克曼后驱），0x101 后两个 int16 恒 0
 *   - 新增 0x104 转向+云台指令、0x207 舵机反馈
 *   - 调试输出从 RTT 换成 USART1（见 console.h）
 * ========================================================================== */

/* ---------------------------------------------------------------------------
 * CAN ID
 *   0x1xx = 控制（ID 越小仲裁优先级越高）
 *   0x2xx = 遥测
 * ------------------------------------------------------------------------- */
#define CAN_ID_MOTOR_CMD    0x101   /* 上位机→MCU: 轮速目标 mm/s, DLC=8 (100Hz) */
#define CAN_ID_ESTOP        0x102   /* 上位机→MCU: 急停, DLC=1 (事件) */
#define CAN_ID_PID_CONFIG   0x103   /* 上位机→MCU: PID/前馈调参, DLC=8 (事件) */
#define CAN_ID_ACTUATOR_CMD 0x104   /* 上位机→MCU: 转向+云台角度, DLC=8 (50Hz) */

#define CAN_ID_MOTOR_SPEED  0x201   /* MCU→上位机: 轮速 mm/s, DLC=8 (125Hz) */
#define CAN_ID_MOTOR_PWM    0x202   /* MCU→上位机: PWM 输出, DLC=8 (10Hz) */
#define CAN_ID_IMU_ACCEL    0x203   /* MCU→上位机: 加速度原始值, DLC=6 (250Hz) */
#define CAN_ID_IMU_GYRO     0x204   /* MCU→上位机: 陀螺原始值, DLC=6 (250Hz) */
#define CAN_ID_IMU_MAG      0x205   /* MCU→上位机: 磁力+温度, DLC=8 (20Hz) */
#define CAN_ID_SYS_STATUS   0x206   /* MCU→上位机: 状态+电压, DLC=4 (1Hz) */
#define CAN_ID_ACTUATOR_FB  0x207   /* MCU→上位机: 舵机反馈, DLC=6 (50Hz) */

/* 量纲（与 ROS2 侧 robot_can_gateway/can_protocol.hpp 保持一致）
 *   0x201: int16 mm/s
 *   0x203: int16 raw, /8192*9.80665 = m/s²
 *   0x204: int16 raw, /65.536 = °/s
 *   0x205: int16 raw mag *0.15 = µT；int16 raw temp /333.87+21 = °C
 *   0x104/0x207: int16 0.01° */

/* ---------------------------------------------------------------------------
 * 0x102 急停命令码
 * ------------------------------------------------------------------------- */
#define ESTOP_ENGAGE        0x01
#define ESTOP_RELEASE       0x00

/* ---------------------------------------------------------------------------
 * 0x206 系统状态标志
 * ------------------------------------------------------------------------- */
#define SYS_FLAG_ESTOP      (1u << 0)
#define SYS_FLAG_FAULT      (1u << 1)
#define SYS_FLAG_IMU_READY  (1u << 2)
#define SYS_FLAG_LOW_BATTERY (1u << 3)

/* ---------------------------------------------------------------------------
 * 0x104 执行器指令布局
 *   data[0..1] int16 steer_cdeg   转向角，0.01°，左正
 *   data[2..3] int16 pan_cdeg     云台水平，0.01°
 *   data[4..5] int16 tilt_cdeg    云台俯仰，0.01°
 *   data[6]    uint8 mode         0=仅速度 1=速度+角度
 *   data[7]    uint8 reserved
 * ------------------------------------------------------------------------- */

/* ---------------------------------------------------------------------------
 * 接收环形缓冲
 *
 * 深度必须大于最坏中断突发：3 帧 × 200Hz 突发 = 600 帧/秒，
 * 任务以 1kHz 排空 → 64 绰绰有余。
 * ------------------------------------------------------------------------- */
#define CAN_RX_RINGBUF_SIZE 64

typedef struct {
    CAN_RxHeaderTypeDef header;
    uint8_t             data[8];
} CanRxFrame;

typedef struct {
    CanRxFrame      buf[CAN_RX_RINGBUF_SIZE];
    volatile uint32_t head;     /* ISR 写 */
    volatile uint32_t tail;     /* 任务读 */
} CanRingBuf;

/* ---------------------------------------------------------------------------
 * 公共 API
 * ------------------------------------------------------------------------- */

/** 小端打包 int16 */
static inline void put_i16(uint8_t *buf, int16_t v)
{
    buf[0] = (uint8_t)v;
    buf[1] = (uint8_t)((uint16_t)v >> 8);
}

/** 小端解包 int16 */
static inline int16_t get_i16(const uint8_t *buf)
{
    return (int16_t)((uint16_t)buf[0] | ((uint16_t)buf[1] << 8));
}

/** 小端解包 int32 */
static inline int32_t get_i32(const uint8_t *buf)
{
    return (int32_t)((uint32_t)buf[0]
                   | ((uint32_t)buf[1] << 8)
                   | ((uint32_t)buf[2] << 16)
                   | ((uint32_t)buf[3] << 24));
}

/**
 * 一次性初始化：配置滤波器、启动 CAN、开 RX 中断。
 * 必须在 MX_CAN1_Init() 之后、任何收发之前调用。
 */
void can_protocol_init(void);

/**
 * 发送一帧（非阻塞）。返回 0 成功，-1 表示三个邮箱全忙（丢帧）。
 */
int can_send_frame(uint32_t std_id, const uint8_t *data, uint8_t dlc);

/** [事件] 发急停帧 0x102 */
int can_send_estop(uint8_t state);

/** [事件] 发 PID 调参帧 0x103 */
int can_send_pid_config(uint8_t motor_id, uint8_t param_type, float value);

/** [1Hz] 发系统状态帧 0x206 */
int can_send_sys_status(void);

/** [125Hz] 发轮速遥测 0x201 */
int can_send_motor_speed(void);

/** [250Hz] 发加速度原始值 0x203 */
int can_send_imu_accel(void);

/** [250Hz] 发陀螺原始值 0x204 */
int can_send_imu_gyro(void);

/** [20Hz] 发温度 0x205（本板无磁力计，磁力部分填 0） */
int can_send_imu_temp(void);

/** [10Hz] 发 PWM 遥测 0x202 */
int can_send_motor_pwm(void);

/** [50Hz] 发舵机反馈 0x207 */
int can_send_actuator_fb(void);

/**
 * 从环形缓冲取帧、解码、分发。
 * 在 cmd 任务里调用（由 ISR 的 vTaskNotifyGiveFromISR 唤醒）。
 */
void can_command_process(void);

/** ISR 回调：把收到的帧压入环形缓冲 */
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan);

int can_ringbuf_is_empty(void);
int can_ringbuf_is_full(void);

/** 构建 0x206 的状态标志 */
uint8_t can_get_status_flags(void);
uint8_t can_get_fault_code(void);

/** 急停是否激活（其他模块可查询） */
uint8_t can_estop_active(void);

#ifdef __cplusplus
}
#endif

#endif /* __CAN_PROTOCOL_H__ */
