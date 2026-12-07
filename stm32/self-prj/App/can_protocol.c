#include "can_protocol.h"
#include "motor.h"
#include "imu.h"
#include "ackermann.h"
#include "gimbal.h"
#include "battery.h"
#include "console.h"
#include "app_tasks.h"
#include "FreeRTOS.h"
#include "task.h"
#include <string.h>

/* ==========================================================================
 * CAN 鍗忚瀹炵幇
 *
 * 婊ゆ尝鍣細鎺╃爜妯″紡锛屽彧鎺ユ敹 0x100..0x10F锛堟帶鍒跺抚锛夈€? *   杩欐槸 prj 鐨勫仛娉曪紝鑳芥护鎺夋€荤嚎涓婂叾浠栬澶囩殑娴侀噺銆? *   鎺╃爜 0x7F0 = 浜岃繘鍒?0111 1111 0000锛屽嵆楂?7 浣嶅繀椤诲尮閰?0x100銆? * ========================================================================== */

static CanRingBuf  s_rbuf;
static uint8_t     s_estop_active;
static uint8_t     s_fault_code;
static uint32_t    s_rx_overflow;   /* 鐜舰缂撳啿婧㈠嚭璁℃暟锛堣瘖鏂敤锛?*/

/* ---------------------------------------------------------------------------
 * 鍒濆鍖? * ------------------------------------------------------------------------- */
void can_protocol_init(void)
{
    CAN_FilterTypeDef f = {0};

    memset(&s_rbuf, 0, sizeof(s_rbuf));
    s_estop_active = 0;
    s_fault_code   = 0;
    s_rx_overflow  = 0;

    /* 婊ゆ尝鍣?0锛氭帺鐮佹ā寮忥紝ID 0x100..0x10F锛屾寕 FIFO0 */
    f.FilterBank           = 0;
    f.FilterMode           = CAN_FILTERMODE_IDMASK;
    f.FilterScale          = CAN_FILTERSCALE_32BIT;
    f.FilterIdHigh         = (uint16_t)((CAN_ID_MOTOR_CMD << 5) & 0xFFFFu);
    f.FilterIdLow          = 0x0000;
    f.FilterMaskIdHigh     = (uint16_t)((0x7F0u << 5) & 0xFFFFu);
    f.FilterMaskIdLow      = 0x0000;
    f.FilterFIFOAssignment = CAN_RX_FIFO0;
    f.FilterActivation     = ENABLE;
    f.SlaveStartFilterBank = 14;    /* 鍗?CAN 鏃舵棤鍏筹紝濉粯璁ゅ€?*/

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
 * 鐜舰缂撳啿锛堝崟鐢熶骇鑰?ISR / 鍗曟秷璐硅€呬换鍔★紝鏃犻渶鍔犻攣锛? * ------------------------------------------------------------------------- */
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
        return -1;      /* 婊★紝涓㈠抚 */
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
 * ISR锛氭帴鏀跺洖璋? *
 * 鍙仛鏈€灏戠殑娲伙細浠庣‖浠?FIFO 鎷峰埌杞欢鐜舰缂撳啿锛?5碌s锛夛紝
 * 鐒跺悗閫氱煡 cmd 浠诲姟銆傝В鐮佺暀缁欎换鍔′笂涓嬫枃銆? * ------------------------------------------------------------------------- */
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    CAN_RxHeaderTypeDef hdr;
    uint8_t data[8];

    if (hcan->Instance != CAN1) {
        return;
    }

    /* 涓€娆′腑鏂彲鑳芥湁澶氬抚鎸傝捣锛屽叏閮ㄥ彇绌?*/
    while (HAL_CAN_GetRxFifoFillLevel(hcan, CAN_RX_FIFO0) > 0) {
        if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &hdr, data) != HAL_OK) {
            break;
        }
        (void)ringbuf_push(&hdr, data);
    }

    /* 鍞ら啋 cmd 浠诲姟锛堝鏋滃凡鍒涘缓锛?*/
    if (g_cmd_task_handle != NULL) {
        BaseType_t woken = pdFALSE;
        vTaskNotifyGiveFromISR(g_cmd_task_handle, &woken);
        portYIELD_FROM_ISR(woken);
    }
}

/* ---------------------------------------------------------------------------
 * 鍙戦€? * ------------------------------------------------------------------------- */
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
        /* 閭婊★細鍏堣姹備腑姝㈠叏閮ㄤ笁涓偖绠辩殑寰呭彂甯э紝鍐嶉噸璇曚竴娆°€?         * 瀹忓悕鏄?CAN_TX_MAILBOX0/1/2锛堟棤涓嬪垝绾匡級锛岃 stm32f4xx_hal_can.h:462 */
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
    /* 0x205 鍘熸湰鏄?纾佸姏(6B) + 娓╁害(2B)銆傛湰鏉挎棤纾佸姏璁★紝纾佸姏濉?0锛?     * 娓╁害鏀惧湪 data[6..7]銆俁OS2 渚ф寜鍘熸牸寮忚В鏋愶紝鍓?6 瀛楄妭鎭?0 鍗宠〃绀烘棤纾佸姏銆?*/
    uint8_t buf[8] = {0};
    imu_lock();
    put_i16(&buf[6], g_imu_data.temp);
    imu_unlock();
    return can_send_frame(CAN_ID_IMU_MAG, buf, 8);
}

int can_send_actuator_fb(void)
{
    /* 闃舵 5/6 鎺ュ叆鑸垫満鍚庡～鍏呯湡瀹炶搴︼紝鐜板湪鍏堝洖 0 */
    uint8_t buf[6] = {0};
    return can_send_frame(CAN_ID_ACTUATOR_FB, buf, 6);
}

int can_send_sys_status(void)
{
    uint8_t buf[4];
    const Battery *bat = battery_get();
    uint16_t mv = bat->valid ? bat->vbat_mv : 0u;

    buf[0] = can_get_status_flags();
    buf[1] = can_get_fault_code();
    /* battery_mV 灏忕锛涙湭璇诲埌鏃朵负 0锛屼笂浣嶆満鎹鍖哄垎銆?V銆嶅拰銆屾湭灏辩华銆?*/
    buf[2] = (uint8_t)(mv & 0xFFu);
    buf[3] = (uint8_t)(mv >> 8);
    return can_send_frame(CAN_ID_SYS_STATUS, buf, 4);
}

/* ---------------------------------------------------------------------------
 * 鐘舵€佹煡璇? * ------------------------------------------------------------------------- */
uint8_t can_estop_active(void)
{
    return s_estop_active;
}

uint8_t can_get_status_flags(void)
{
    uint8_t f = 0;
    if (s_estop_active)      f |= SYS_FLAG_ESTOP;
    if (s_fault_code)        f |= SYS_FLAG_FAULT;
    if (g_imu_ready)         f |= SYS_FLAG_IMU_READY;
    if (battery_is_low())    f |= SYS_FLAG_LOW_BATTERY;
    return f;
}

uint8_t can_get_fault_code(void)
{
    return s_fault_code;
}

/* ---------------------------------------------------------------------------
 * 鍛戒护鍒嗗彂锛坈md 浠诲姟涓婁笅鏂囷級
 * ------------------------------------------------------------------------- */
void can_command_process(void)
{
    CanRxFrame fr;

    while (ringbuf_pop(&fr) == 0) {
        const uint32_t id  = fr.header.StdId;
        const uint8_t *d   = fr.data;

        switch (id) {
        case CAN_ID_MOTOR_CMD: {
            /* 0x101: 4脳int16 mm/s锛岄『搴?[M1(鍙冲悗), M2(宸﹀悗), M3, M4]
             *
             * 闃垮厠鏇兼ā寮忎笅涓嶇洿鎺ュ啓鐢垫満锛岃€屾槸鍙嶆帹鎴?(v, 蠅) 鍐嶈繃杩愬姩瀛︼細
             *   v   = (v_L + v_R) / 2
             *   蠅   = (v_R - v_L) / W
             *   未   = atan(蠅路L / v)      鈫?鐢?ackermann_set_cmd 鍐呴儴璁＄畻
             *
             * 杩欐牱 ROS2 渚х幇鏈夌殑宸€熺綉鍏筹紙robot_can_gateway 鐨?             * inverse_kinematics锛夊彲浠ュ師鏍蜂娇鐢紝杞悜瑙掔敱 MCU 鍙嶇畻銆?             */
            if (s_estop_active) {
                break;
            }
            int16_t v_r_rear = get_i16(&d[0]);      /* M1 = 鍙冲悗 */
            int16_t v_l_rear = get_i16(&d[2]);      /* M2 = 宸﹀悗 */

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
                ackermann_set_enabled(0);   /* 杞悜鍥炰腑 + 杞€熸竻闆?*/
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
            /* 0x104 鎵ц鍣ㄦ寚浠?             *   data[0..1] int16 steer_cdeg   杞悜瑙掞紝0.01掳锛坢ode=1 鏃剁敓鏁堬級
             *   data[2..3] int16 pan_cdeg     浜戝彴姘村钩锛?.01掳
             *   data[4..5] int16 tilt_cdeg    浜戝彴淇话锛?.01掳
             *   data[6]    uint8 mode         0=閫熷害妯″紡锛堝拷鐣?steer锛岀敱 0x101 椹卞姩锛?             *                                 1=鐩存帴瑙掑害妯″紡锛堢敤 steer_cdeg锛?             *   data[7]    uint8 reserved
             *
             * 浜戝彴瑙掑害鏃犳潯浠舵洿鏂帮紱杞悜瑙掑彧鍦?mode=1 鏃剁敓鏁堛€?*/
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
