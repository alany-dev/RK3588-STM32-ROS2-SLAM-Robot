#include "can_protocol.h"
#include "motor.h"
#include "imu.h"
#include "ackermann.h"
#include "gimbal.h"
#include "console.h"
#include "app_tasks.h"
#include "FreeRTOS.h"
#include "task.h"
#include <string.h>

/* ==========================================================================
 * CAN 协议实现
 *
 * 滤波器：掩码模式，只接收 0x100..0x10F（控制帧）。
 *   这是 prj 的做法，能滤掉总线上其他设备的流量。
 *   掩码 0x7F0 = 二进制 0111 1111 0000，即高 7 位必须匹配 0x100。
 * ========================================================================== */

static CanRingBuf  s_rbuf;
static uint8_t     s_estop_active;
static uint8_t     s_fault_code;
static uint32_t    s_rx_overflow;   /* 环形缓冲溢出计数（诊断用） */

/* ---------------------------------------------------------------------------
 * 初始化
 * ------------------------------------------------------------------------- */
void can_protocol_init(void)
{
    CAN_FilterTypeDef f = {0};

    memset(&s_rbuf, 0, sizeof(s_rbuf));
    s_estop_active = 0;
    s_fault_code   = 0;
    s_rx_overflow  = 0;

    /* 滤波器 0：掩码模式，ID 0x100..0x10F，挂 FIFO0 */
    f.FilterBank           = 0;
    f.FilterMode           = CAN_FILTERMODE_IDMASK;
    f.FilterScale          = CAN_FILTERSCALE_32BIT;
    f.FilterIdHigh         = (uint16_t)((CAN_ID_MOTOR_CMD << 5) & 0xFFFFu);
    f.FilterIdLow          = 0x0000;
    f.FilterMaskIdHigh     = (uint16_t)((0x7F0u << 5) & 0xFFFFu);
    f.FilterMaskIdLow      = 0x0000;
    f.FilterFIFOAssignment = CAN_RX_FIFO0;
    f.FilterActivation     = ENABLE;
    f.SlaveStartFilterBank = 14;    /* 单 CAN 时无关，填默认值 */

    if (HAL_CAN_ConfigFilter(&hcan1, &f) != HAL_OK) {
        s_fault_code = 0x01;
        console_printf("[CAN] filter config failed\r\n");
        return;
    }

    if (HAL_CAN_Start(&hcan1) != HAL_OK) {
        s_fault_code = 0x02;
        console_printf("[CAN] start failed\r\n");
        return;
    }

    if (HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING) != HAL_OK) {
        s_fault_code = 0x03;
        console_printf("[CAN] notification failed\r\n");
        return;
    }

    console_printf("[CAN] init ok, 500kbps, filter 0x100-0x10F\r\n");
}

/* ---------------------------------------------------------------------------
 * 环形缓冲（单生产者 ISR / 单消费者任务，无需加锁）
 * ------------------------------------------------------------------------- */
int can_ringbuf_is_empty(void)
{
    return (s_rbuf.head == s_rbuf.tail) ? 1 : 0;
}

int can_ringbuf_is_full(void)
{
    return (((s_rbuf.head + 1u) % CAN_RX_RINGBUF_SIZE) == s_rbuf.tail) ? 1 : 0;
}

static int ringbuf_push(const CAN_RxHeaderTypeDef *hdr, const uint8_t *data)
{
    uint32_t next = (s_rbuf.head + 1u) % CAN_RX_RINGBUF_SIZE;
    if (next == s_rbuf.tail) {
        s_rx_overflow++;
        return -1;      /* 满，丢帧 */
    }
    s_rbuf.buf[s_rbuf.head].header = *hdr;
    memcpy(s_rbuf.buf[s_rbuf.head].data, data, 8);
    s_rbuf.head = next;
    return 0;
}

static int ringbuf_pop(CanRxFrame *out)
{
    if (s_rbuf.head == s_rbuf.tail) {
        return -1;
    }
    *out = s_rbuf.buf[s_rbuf.tail];
    s_rbuf.tail = (s_rbuf.tail + 1u) % CAN_RX_RINGBUF_SIZE;
    return 0;
}

/* ---------------------------------------------------------------------------
 * ISR：接收回调
 *
 * 只做最少的活：从硬件 FIFO 拷到软件环形缓冲（<5µs），
 * 然后通知 cmd 任务。解码留给任务上下文。
 * ------------------------------------------------------------------------- */
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    CAN_RxHeaderTypeDef hdr;
    uint8_t data[8];

    if (hcan->Instance != CAN1) {
        return;
    }

    /* 一次中断可能有多帧挂起，全部取空 */
    while (HAL_CAN_GetRxFifoFillLevel(hcan, CAN_RX_FIFO0) > 0) {
        if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &hdr, data) != HAL_OK) {
            break;
        }
        (void)ringbuf_push(&hdr, data);
    }

    /* 唤醒 cmd 任务（如果已创建） */
    if (g_cmd_task_handle != NULL) {
        BaseType_t woken = pdFALSE;
        vTaskNotifyGiveFromISR(g_cmd_task_handle, &woken);
        portYIELD_FROM_ISR(woken);
    }
}

/* ---------------------------------------------------------------------------
 * 发送
 * ------------------------------------------------------------------------- */
int can_send_frame(uint32_t std_id, const uint8_t *data, uint8_t dlc)
{
    CAN_TxHeaderTypeDef hdr;
    uint32_t mailbox;

    if (dlc > 8u) {
        dlc = 8u;
    }

    hdr.StdId              = std_id;
    hdr.ExtId              = 0;
    hdr.IDE                = CAN_ID_STD;
    hdr.RTR                = CAN_RTR_DATA;
    hdr.DLC                = dlc;
    hdr.TransmitGlobalTime = DISABLE;

    if (HAL_CAN_AddTxMessage(&hcan1, &hdr, (uint8_t *)data, &mailbox) != HAL_OK) {
        /* 邮箱满：先请求中止全部三个邮箱的待发帧，再重试一次。
         * 宏名是 CAN_TX_MAILBOX0/1/2（无下划线），见 stm32f4xx_hal_can.h:462 */
        (void)HAL_CAN_AbortTxRequest(&hcan1, CAN_TX_MAILBOX0 |
                                              CAN_TX_MAILBOX1 |
                                              CAN_TX_MAILBOX2);
        if (HAL_CAN_AddTxMessage(&hcan1, &hdr, (uint8_t *)data, &mailbox) != HAL_OK) {
            return -1;
        }
    }
    return 0;
}

int can_send_estop(uint8_t state)
{
    uint8_t buf[1] = { state };
    return can_send_frame(CAN_ID_ESTOP, buf, 1);
}

int can_send_pid_config(uint8_t motor_id, uint8_t param_type, float value)
{
    uint8_t buf[8] = {0};
    union { float f; uint32_t u; } cv;

    cv.f = value;
    buf[0] = motor_id;
    buf[1] = param_type;
    buf[2] = (uint8_t)(cv.u);
    buf[3] = (uint8_t)(cv.u >> 8);
    buf[4] = (uint8_t)(cv.u >> 16);
    buf[5] = (uint8_t)(cv.u >> 24);
    return can_send_frame(CAN_ID_PID_CONFIG, buf, 6);
}

int can_send_motor_speed(void)
{
    uint8_t buf[8];
    for (int i = 0; i < 4; ++i) {
        Motor *m = motor_get((MotorID)i);
        int16_t v = (m != NULL) ? m->actual_speed : 0;
        put_i16(&buf[i * 2], v);
    }
    return can_send_frame(CAN_ID_MOTOR_SPEED, buf, 8);
}

int can_send_motor_pwm(void)
{
    uint8_t buf[8];
    for (int i = 0; i < 4; ++i) {
        Motor *m = motor_get((MotorID)i);
        int16_t v = (m != NULL) ? (int16_t)m->pwm_output : 0;
        put_i16(&buf[i * 2], v);
    }
    return can_send_frame(CAN_ID_MOTOR_PWM, buf, 8);
}

int can_send_imu_accel(void)
{
    uint8_t buf[6];
    imu_lock();
    put_i16(&buf[0], g_imu_data.accel[0]);
    put_i16(&buf[2], g_imu_data.accel[1]);
    put_i16(&buf[4], g_imu_data.accel[2]);
    imu_unlock();
    return can_send_frame(CAN_ID_IMU_ACCEL, buf, 6);
}

int can_send_imu_gyro(void)
{
    uint8_t buf[6];
    imu_lock();
    put_i16(&buf[0], g_imu_data.gyro[0]);
    put_i16(&buf[2], g_imu_data.gyro[1]);
    put_i16(&buf[4], g_imu_data.gyro[2]);
    imu_unlock();
    return can_send_frame(CAN_ID_IMU_GYRO, buf, 6);
}

int can_send_imu_temp(void)
{
    /* 0x205 原本是 磁力(6B) + 温度(2B)。本板无磁力计，磁力填 0，
     * 温度放在 data[6..7]。ROS2 侧按原格式解析，前 6 字节恒 0 即表示无磁力。 */
    uint8_t buf[8] = {0};
    imu_lock();
    put_i16(&buf[6], g_imu_data.temp);
    imu_unlock();
    return can_send_frame(CAN_ID_IMU_MAG, buf, 8);
}

int can_send_actuator_fb(void)
{
    /* 阶段 5/6 接入舵机后填充真实角度，现在先回 0 */
    uint8_t buf[6] = {0};
    return can_send_frame(CAN_ID_ACTUATOR_FB, buf, 6);
}

int can_send_sys_status(void)
{
    uint8_t buf[4];
    buf[0] = can_get_status_flags();
    buf[1] = can_get_fault_code();
    buf[2] = 0;     /* battery_mV 低字节，阶段 7 接入 ADC */
    buf[3] = 0;
    return can_send_frame(CAN_ID_SYS_STATUS, buf, 4);
}

/* ---------------------------------------------------------------------------
 * 状态查询
 * ------------------------------------------------------------------------- */
uint8_t can_estop_active(void)
{
    return s_estop_active;
}

uint8_t can_get_status_flags(void)
{
    uint8_t f = 0;
    if (s_estop_active) f |= SYS_FLAG_ESTOP;
    if (s_fault_code)   f |= SYS_FLAG_FAULT;
    if (g_imu_ready)    f |= SYS_FLAG_IMU_READY;
    /* SYS_FLAG_LOW_BATTERY 在阶段 7 接入 ADC 后置位 */
    return f;
}

uint8_t can_get_fault_code(void)
{
    return s_fault_code;
}

/* ---------------------------------------------------------------------------
 * 命令分发（cmd 任务上下文）
 * ------------------------------------------------------------------------- */
void can_command_process(void)
{
    CanRxFrame fr;

    while (ringbuf_pop(&fr) == 0) {
        const uint32_t id  = fr.header.StdId;
        const uint8_t *d   = fr.data;

        switch (id) {
        case CAN_ID_MOTOR_CMD: {
            /* 0x101: 4×int16 mm/s，顺序 [M1(右后), M2(左后), M3, M4]
             *
             * 阿克曼模式下不直接写电机，而是反推成 (v, ω) 再过运动学：
             *   v   = (v_L + v_R) / 2
             *   ω   = (v_R - v_L) / W
             *   δ   = atan(ω·L / v)      ← 由 ackermann_set_cmd 内部计算
             *
             * 这样 ROS2 侧现有的差速网关（robot_can_gateway 的
             * inverse_kinematics）可以原样使用，转向角由 MCU 反算。
             */
            if (s_estop_active) {
                break;
            }
            int16_t v_r_rear = get_i16(&d[0]);      /* M1 = 右后 */
            int16_t v_l_rear = get_i16(&d[2]);      /* M2 = 左后 */

            const Ackermann *ak = ackermann_get();
            float v_l = (float)v_l_rear;
            float v_r = (float)v_r_rear;
            float v   = 0.5f * (v_l + v_r);
            float omega = (v_r - v_l) / (ak->track_mm > 1.0f ? ak->track_mm : 1.0f);

            ackermann_set_cmd(v, omega);
            break;
        }

        case CAN_ID_ESTOP: {
            uint8_t cmd = d[0];
            if (cmd == ESTOP_ENGAGE) {
                s_estop_active = 1;
                ackermann_set_enabled(0);   /* 转向回中 + 轮速清零 */
                motor_control_stop_all();
                console_printf("[CAN] ESTOP engaged\r\n");
            } else if (cmd == ESTOP_RELEASE) {
                s_estop_active = 0;
                ackermann_set_enabled(1);
                console_printf("[CAN] ESTOP released\r\n");
            }
            break;
        }

        case CAN_ID_PID_CONFIG: {
            uint8_t motor_id  = d[0];
            uint8_t param_type = d[1];
            union { float f; uint32_t u; } cv;
            cv.u = (uint32_t)d[2]
                 | ((uint32_t)d[3] << 8)
                 | ((uint32_t)d[4] << 16)
                 | ((uint32_t)d[5] << 24);

            if (motor_id < MOTOR_COUNT) {
                Motor *m = motor_get((MotorID)motor_id);
                if (m != NULL) {
                    switch (param_type) {
                    case 0: m->pid.Kp = cv.f; break;
                    case 1: m->pid.Ki = cv.f; break;
                    case 2: m->pid.Kd = cv.f; break;
                    case 3: m->ff_gain  = cv.f; break;
                    default: break;
                    }
                }
            }
            break;
        }

        case CAN_ID_ACTUATOR_CMD: {
            /* 0x104 执行器指令
             *   data[0..1] int16 steer_cdeg   转向角，0.01°（mode=1 时生效）
             *   data[2..3] int16 pan_cdeg     云台水平，0.01°
             *   data[4..5] int16 tilt_cdeg    云台俯仰，0.01°
             *   data[6]    uint8 mode         0=速度模式（忽略 steer，由 0x101 驱动）
             *                                 1=直接角度模式（用 steer_cdeg）
             *   data[7]    uint8 reserved
             *
             * 云台角度无条件更新；转向角只在 mode=1 时生效。 */
            int16_t pan_cdeg  = get_i16(&d[2]);
            int16_t tilt_cdeg = get_i16(&d[4]);
            uint8_t mode      = d[6];

            if (mode == 1u) {
                int16_t steer_cdeg = get_i16(&d[0]);
                ackermann_set_steer((float)steer_cdeg * 0.01f * DEG2RAD);
            }

            gimbal_set_angle((float)pan_cdeg  * 0.01f,
                             (float)tilt_cdeg * 0.01f,
                             150u);
            break;
        }

        default:
            break;
        }
    }
}
