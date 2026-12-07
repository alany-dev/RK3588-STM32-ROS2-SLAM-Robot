#include "shell.h"
#include "console.h"
#include "motor.h"
#include "encoder.h"
#include "ackermann.h"
#include "gimbal.h"
#include "battery.h"
#include "imu.h"
#include "pwm_servo_porting.h"
#include "servo_param.h"
#include "app_tasks.h"
#include "oled.h"
#include "usart.h"
#include "cmsis_os.h"
#include <string.h>
#include <stdlib.h>

/* ==========================================================================
 * 串口命令行实现
 *
 * 数据通路
 * --------
 *   字节 → s_rx_ring（ISR 写、任务读）→ 拆行 → argv 分发 → console_printf
 *
 * 并发约定
 * --------
 *   s_rx_head 只由 ISR 写，s_rx_tail 只由任务写，两者都是单调递增，
 *   天然无锁（单生产者单消费者）。溢出时丢新字节并计数，不覆盖旧数据 ——
 *   命令行丢一个字符比错乱更安全。
 * ========================================================================== */

#define SHELL_RX_RING_SIZE   128u    /* 必须是 2 的幂 */
#define SHELL_RX_RING_MASK   (SHELL_RX_RING_SIZE - 1u)
#define SHELL_LINE_MAX       64u

static volatile uint8_t  s_rx_ring[SHELL_RX_RING_SIZE];
static volatile uint16_t s_rx_head;
static volatile uint16_t s_rx_tail;
static volatile uint32_t s_rx_overflow;

static uint8_t           s_rx_byte;         /* HAL 单字节接收的落点 */
static TaskHandle_t      s_shell_task = NULL;

static char    s_line[SHELL_LINE_MAX];
static uint8_t s_line_len;

/* ---------------------------------------------------------------------------
 * 输出辅助
 * ------------------------------------------------------------------------- */

static void echo_char(char c)
{
    (void)console_write(&c, 1u);
}

/* ---------------------------------------------------------------------------
 * 接收侧：ISR
 * ------------------------------------------------------------------------- */

static void shell_arm_rx(void)
{
    (void)HAL_UART_Receive_IT(&huart1, &s_rx_byte, 1u);
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance != USART1) {
        return;
    }

    uint16_t next = (uint16_t)((s_rx_head + 1u) & SHELL_RX_RING_MASK);
    if (next != s_rx_tail) {
        s_rx_ring[s_rx_head] = s_rx_byte;
        s_rx_head = next;
    } else {
        s_rx_overflow++;
    }

    /* 先重新 arm 再通知：通知会触发上下文切换，先 arm 少一个丢字节的窗口 */
    shell_arm_rx();

    BaseType_t woken = pdFALSE;
    if (s_shell_task != NULL) {
        vTaskNotifyGiveFromISR(s_shell_task, &woken);
    }
    portYIELD_FROM_ISR(woken);
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance != USART1) {
        return;
    }
    /* 溢出错误会让接收停摆，必须清标志后重新 arm，否则命令行从此哑掉 */
    __HAL_UART_CLEAR_OREFLAG(huart);
    shell_arm_rx();
}

/* ---------------------------------------------------------------------------
 * 命令实现
 * ------------------------------------------------------------------------- */

static void cmd_help(void)
{
    console_printf(
        "---- 标定命令 ----\r\n"
        " st                 打印状态（速度/转向/云台/电池/舵机脉宽）\r\n"
        " m <i> <v>          单轮目标 mm/s（i=1..2）\r\n"
        " all <v>            两轮同速\r\n"
        " s                  电机全停\r\n"
        " stop               阿克曼停止（转向回中）\r\n"
        " v <v> <w>          阿克曼指令：v mm/s，w rad/s\r\n"
        " steer <deg>        直接给前轮转角（度）\r\n"
        " en <0|1>           阿克曼使能\r\n"
        " sv <n> <us>        舵机 n(1..4) 强制到脉宽 us，不走缓动\r\n"
        " off <n> <us>       舵机 n 偏移（±100us）\r\n"
        " p|i|d <i> <val>    设电机 i 的 PID 参数\r\n"
        " ff <i> <val>       设电机 i 前馈增益\r\n"
        " bat                看电池最近一次读数（cantx 每秒采一次）\r\n"
        " cal                陀螺零偏重标定（车必须静止）\r\n"
        " dbg <0|1>          周期遥测开关（默认关，免得刷屏盖住回显）\r\n"
        " scr <0|1|2>        OLED 页面：0=状态 1=诊断 2=自动轮播\r\n"
        " help               本表\r\n");
}

static void cmd_status(void)
{
    const Ackermann *ak = ackermann_get();
    const Gimbal    *gb = gimbal_get();
    const Battery   *bt = battery_get();

    console_printf("--- ACK --- v=%.1f mm/s  w=%.2f rad/s  steer=%.1f deg  en=%u\r\n",
                   (double)ak->v_mms, (double)ak->omega_rads,
                   (double)(ak->steer_rad * 57.2957795f), (unsigned)ak->enabled);

    console_printf("--- GIMBAL --- pan=%.1f  tilt=%.1f deg\r\n",
                   (double)gb->pan_deg, (double)gb->tilt_deg);

    if (bt->valid) {
        console_printf("--- BAT --- %u mV  (VDDA %u mV)\r\n",
                       (unsigned)bt->vbat_mv, (unsigned)bt->vdda_mv);
    } else {
        console_printf("--- BAT --- 尚未采样（bat 命令可立即读一次）\r\n");
    }

    console_printf("--- SERVO --- S1=%d S2=%d S3=%d S4=%d us\r\n",
                   pwm_servos[0]->duty_raw, pwm_servos[1]->duty_raw,
                   pwm_servos[2]->duty_raw, pwm_servos[3]->duty_raw);

    for (int i = 0; i < MOTOR_COUNT; ++i) {
        const Motor *m = motor_get((MotorID)i);
        console_printf("  M%d tgt=%6d act=%6d pwm=%5ld rpm=%.1f ws=%.1f\r\n",
                       i + 1, (int)m->target_speed, (int)m->actual_speed,
                       (long)m->pwm_output,
                       (double)encoder_get_rpm(&m->encoder),
                       (double)encoder_get_wheel_speed(&m->encoder));
    }

    console_printf("--- SHELL --- stack_free=%u words  rx_overflow=%lu\r\n",
                   (unsigned)uxTaskGetStackHighWaterMark(NULL),
                   (unsigned long)s_rx_overflow);
}

static void cmd_motor(int idx, int v)
{
    if (idx < 1 || idx > MOTOR_COUNT) {
        console_printf("m: i 必须是 1..%d\r\n", MOTOR_COUNT);
        return;
    }
    motor_control_set_target((MotorID)(idx - 1), (int16_t)v);
    console_printf("M%d -> %d mm/s\r\n", idx, v);
}

static void cmd_all(int v)
{
    for (int i = 0; i < MOTOR_COUNT; ++i) {
        motor_control_set_target((MotorID)i, (int16_t)v);
    }
    console_printf("all -> %d mm/s\r\n", v);
}

static void cmd_pid(int idx, char which, float val)
{
    if (idx < 1 || idx > MOTOR_COUNT) {
        console_printf("%c: i 必须是 1..%d\r\n", which, MOTOR_COUNT);
        return;
    }
    Motor *m = motor_get((MotorID)(idx - 1));
    if (m == NULL) {
        return;
    }

    float kp = m->pid.Kp, ki = m->pid.Ki, kd = m->pid.Kd;
    switch (which) {
    case 'p': kp = val; break;
    case 'i': ki = val; break;
    case 'd': kd = val; break;
    default: return;
    }
    pid_set_params(&m->pid, kp, ki, kd);
    console_printf("M%d PID = %.3f / %.3f / %.3f\r\n",
                   idx, (double)kp, (double)ki, (double)kd);
}

static void cmd_servo_force(int n, int us)
{
    if (n < 1 || n > 4) {
        console_printf("sv: n 必须是 1..4\r\n");
        return;
    }
    pwm_servos_force_duty((uint8_t)(n - 1), (uint32_t)us);
    console_printf("S%d -> %d us (min=%d max=%d)\r\n",
                   n, pwm_servos[n - 1]->duty_raw,
                   pwm_servos[n - 1]->min_duty, pwm_servos[n - 1]->max_duty);
}

/* ---------------------------------------------------------------------------
 * 拆行与分发
 * ------------------------------------------------------------------------- */

static int shell_pop(uint8_t *out)
{
    if (s_rx_tail == s_rx_head) {
        return -1;
    }
    *out = s_rx_ring[s_rx_tail];
    s_rx_tail = (uint16_t)((s_rx_tail + 1u) & SHELL_RX_RING_MASK);
    return 0;
}

static void shell_dispatch(void)
{
    /* 去掉尾部空白 */
    while (s_line_len > 0u &&
           (s_line[s_line_len - 1u] == ' ' || s_line[s_line_len - 1u] == '\t')) {
        s_line_len--;
    }
    s_line[s_line_len] = '\0';

    if (s_line_len == 0u) {
        return;
    }

    /* 切词：最多 4 个 */
    char *argv[4];
    int   argc = 0;
    char *p = s_line;
    while (*p != '\0' && argc < 4) {
        while (*p == ' ' || *p == '\t') {
            p++;
        }
        if (*p == '\0') {
            break;
        }
        argv[argc++] = p;
        while (*p != '\0' && *p != ' ' && *p != '\t') {
            p++;
        }
        if (*p != '\0') {
            *p++ = '\0';
        }
    }
    if (argc == 0) {
        return;
    }

    const char *cmd = argv[0];

    if (strcmp(cmd, "help") == 0 || strcmp(cmd, "?") == 0) {
        cmd_help();
    } else if (strcmp(cmd, "st") == 0) {
        cmd_status();
    } else if (strcmp(cmd, "m") == 0 && argc >= 3) {
        cmd_motor(atoi(argv[1]), atoi(argv[2]));
    } else if (strcmp(cmd, "all") == 0 && argc >= 2) {
        cmd_all(atoi(argv[1]));
    } else if (strcmp(cmd, "s") == 0) {
        motor_control_stop_all();
        console_printf("motor stopped\r\n");
    } else if (strcmp(cmd, "stop") == 0) {
        ackermann_stop();
        console_printf("ackermann stopped, steer centered\r\n");
    } else if (strcmp(cmd, "v") == 0 && argc >= 3) {
        float v = strtof(argv[1], NULL);
        float w = strtof(argv[2], NULL);
        ackermann_set_cmd(v, w);
        const Ackermann *ak = ackermann_get();
        console_printf("v=%.1f w=%.2f -> steer=%.1f deg\r\n",
                       (double)ak->v_mms, (double)ak->omega_rads,
                       (double)(ak->steer_rad * 57.2957795f));
    } else if (strcmp(cmd, "steer") == 0 && argc >= 2) {
        float deg = strtof(argv[1], NULL);
        ackermann_set_steer(deg * 0.0174532925f);
        console_printf("steer -> %.1f deg\r\n",
                       (double)(ackermann_get()->steer_rad * 57.2957795f));
    } else if (strcmp(cmd, "en") == 0 && argc >= 2) {
        ackermann_set_enabled((uint8_t)(atoi(argv[1]) != 0));
        console_printf("ackermann enabled=%u\r\n",
                       (unsigned)ackermann_get()->enabled);
    } else if (strcmp(cmd, "sv") == 0 && argc >= 3) {
        cmd_servo_force(atoi(argv[1]), atoi(argv[2]));
    } else if (strcmp(cmd, "off") == 0 && argc >= 3) {
        int n = atoi(argv[1]);
        if (n >= 1 && n <= 4) {
            pwm_servo_set_offset(pwm_servos[n - 1], atoi(argv[2]));
            console_printf("S%d offset=%d\r\n", n, pwm_servos[n - 1]->offset);
        } else {
            console_printf("off: n 必须是 1..4\r\n");
        }
    } else if ((strcmp(cmd, "p") == 0 || strcmp(cmd, "i") == 0 ||
                strcmp(cmd, "d") == 0) && argc >= 3) {
        cmd_pid(atoi(argv[1]), cmd[0], strtof(argv[2], NULL));
    } else if (strcmp(cmd, "ff") == 0 && argc >= 3) {
        int idx = atoi(argv[1]);
        if (idx >= 1 && idx <= MOTOR_COUNT) {
            float g = strtof(argv[2], NULL);
            motor_control_set_ff_gain((MotorID)(idx - 1), g);
            console_printf("M%d ff=%.2f\r\n", idx,
                           (double)motor_get((MotorID)(idx - 1))->ff_gain);
        } else {
            console_printf("ff: i 必须是 1..%d\r\n", MOTOR_COUNT);
        }
    } else if (strcmp(cmd, "bat") == 0) {
        /* 不在这里调 battery_update()：ADC1 由 cantx 任务的 0x206 槽每秒读一次，
         * 两个任务同时进 HAL_ADC_Start 时后到的会拿到 HAL_BUSY 而白读一次。
         * 显示最近一次的结果即可，最多旧 1 秒。 */
        const Battery *bt = battery_get();
        if (!bt->valid) {
            console_printf("BAT: 尚未采样（cantx 的 0x206 槽每秒读一次）\r\n");
        } else {
            console_printf("BAT raw_in8=%u raw_vrefint=%u -> %u mV (VDDA %u mV)\r\n",
                           (unsigned)bt->raw_in8, (unsigned)bt->raw_vrefint,
                           (unsigned)bt->vbat_mv, (unsigned)bt->vdda_mv);
        }
    } else if (strcmp(cmd, "cal") == 0) {
        /* 进度和结果由 imu.c 自己打印，这里不重复 */
        imu_calibrate_gyro();
    } else if (strcmp(cmd, "dbg") == 0 && argc >= 2) {
        g_telemetry_enable = (uint8_t)(atoi(argv[1]) != 0);
        console_printf("telemetry=%u\r\n", (unsigned)g_telemetry_enable);
    } else if (strcmp(cmd, "scr") == 0 && argc >= 2) {
        oled_set_page((uint8_t)atoi(argv[1]));
        console_printf("oled page=%u\r\n", (unsigned)oled_get_page());
    } else {
        console_printf("未知命令: %s（help 看列表）\r\n", cmd);
    }
}

/* ---------------------------------------------------------------------------
 * 任务
 * ------------------------------------------------------------------------- */

static void vShellTask(void *argument)
{
    (void)argument;

    for (;;) {
        (void)ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

        uint8_t c;
        while (shell_pop(&c) == 0) {
            if (c == '\r' || c == '\n') {
                if (s_line_len == 0u) {
                    continue;       /* 忽略空行，不重复刷提示符 */
                }
                echo_char('\r');
                echo_char('\n');
                shell_dispatch();
                s_line_len = 0u;
            } else if (c == 0x08u || c == 0x7Fu) {
                if (s_line_len > 0u) {
                    s_line_len--;
                    echo_char('\b');
                    echo_char(' ');
                    echo_char('\b');
                }
            } else if (c == 0x03u) {
                /* Ctrl-C：丢弃当前行 */
                s_line_len = 0u;
                console_printf("^C\r\n");
            } else if (c >= 0x20u && c <= 0x7Eu) {
                if (s_line_len < (SHELL_LINE_MAX - 1u)) {
                    s_line[s_line_len++] = (char)c;
                    echo_char((char)c);
                }
            }
            /* 其它控制字符静默丢弃 */
        }
    }
}

void shell_init(void)
{
    const osThreadAttr_t attr = {
        .name       = "shell",
        .stack_size = 1024,
        .priority   = osPriorityBelowNormal,
    };

    s_shell_task = osThreadNew(vShellTask, NULL, &attr);

    console_printf("[SHELL] USART1 115200 8N1, 输入 help\r\n");
    shell_arm_rx();
}
