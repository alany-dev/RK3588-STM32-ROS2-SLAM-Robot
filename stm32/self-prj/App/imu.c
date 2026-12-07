#include "imu.h"
#include "i2c.h"
#include "console.h"
#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"
#include <math.h>
#include <string.h>

/* ==========================================================================
 * QMI8658 最小驱动 + Madgwick AHRS（6 轴，无磁力计）
 *
 * 为什么重写而不用 TARS 的 QMI8658.c
 * ---------------------------------
 * TARS 的驱动依赖 global.h / lwmem_porting.h / global_conf.h / osDelay，
 * 并且绑在它自己的对象模型（函数指针表）上。直接搬需要拖进一整套 App 框架。
 * 本文件只保留寄存器级 I/O 与必要配置，约 200 行，无外部依赖。
 * ========================================================================== */

extern I2C_HandleTypeDef hi2c2;

/* ---------------------------------------------------------------------------
 * QMI8658 寄存器
 * ------------------------------------------------------------------------- */
#define QMI8658_ADDR            0x6Au     /* 7 位地址；SA0 拉到 3V3 时是 0x6B */
#define QMI8658_ADDR_ALT        0x6Bu     /* 备用地址，init 时两个都试 */

#define QMI_REG_WHO_AM_I        0x00u
#define QMI_REG_CTRL1           0x02u
#define QMI_REG_CTRL2           0x03u
#define QMI_REG_CTRL3           0x04u
#define QMI_REG_CTRL5           0x06u
#define QMI_REG_CTRL7           0x08u
#define QMI_REG_CTRL8           0x09u
#define QMI_REG_RESET           0x60u

#define QMI_REG_TEMP_L          0x33u
#define QMI_REG_AX_L            0x35u
#define QMI_REG_GX_L            0x3Bu

#define QMI_WHO_AM_I_VALUE      0x05u

/* CTRL7 位定义 */
#define QMI_CTRL7_ACC_EN        0x01u
#define QMI_CTRL7_GYR_EN        0x02u
#define QMI_CTRL7_ACC_GYR_EN    (QMI_CTRL7_ACC_EN | QMI_CTRL7_GYR_EN)

/* CTRL1：地址自动递增 + 中断引脚使能
 *
 * 0x60 = bit6(ADDR_AI) | bit5(BE)。写 BE 表示大端？——不，QMI8658 的
 * CTRL1 bit5 是 "Big Endian" 位，置 1 时输出字节序反转。这里沿用 TARS
 * 实测值 0x60|INT1|INT2 = 0x78，其中 0x60 是它的既有配置，去掉会破坏
 * 已在他的板子上验证过的读出顺序。**不要凭手册改这一位。** */
#define QMI_CTRL1_VALUE         0x78u   /* 0x60 | INT2_EN(0x10) | INT1_EN(0x08) */

/* CTRL2：加速度量程 | 输出速率
 *   range = Qmi8658AccRange_8g    = 0x02 << 4 = 0x20
 *   odr   = Qmi8658AccOdr_250Hz   = 0x05
 *   → 0x25，对应 ssvt_a = 1<<12 = 4096 LSB/g */
#define QMI_CTRL2_VALUE         0x25u

/* CTRL3：陀螺量程 | 输出速率
 *   range = Qmi8658GyrRange_1024dps = 6 << 4 = 0x60
 *   odr   = Qmi8658GyrOdr_250Hz     = 0x05
 *   → 0x65，对应 ssvt_g = 32 LSB/(°/s) */
#define QMI_CTRL3_VALUE         0x65u

/* CTRL8：默认 0xC0（低通/高速滤波相关），沿用 TARS 实测值 */
#define QMI_CTRL8_DEFAULT       0xC0u

/* 实际使用的地址，init 时确定 */
static uint8_t s_addr = QMI8658_ADDR;

/* ---------------------------------------------------------------------------
 * 全局状态
 * ------------------------------------------------------------------------- */
ImuData  g_imu_data;
Attitude g_attitude;
uint8_t  g_imu_ready;
int16_t  g_gyro_bias[3];

static Madgwick s_filter;
static SemaphoreHandle_t s_lock;

/* 量程换算：CTRL2/CTRL3 配置为 ±8g / ±1024dps
 *
 * QMI8658 的 16 位输出：
 *   ±8g     → 4096 LSB/g  → m/s² = raw / 4096 * 9.80665
 *   ±1024dps→ 32 LSB/(°/s) → °/s   = raw / 32
 * 温度：raw / 256 + 25  (°C)，QMI8658 手册
 */
#define ACCEL_LSB_PER_G     4096.0f
#define GYRO_LSB_PER_DPS    32.0f
#define TEMP_LSB_PER_DEG    256.0f
#define TEMP_OFFSET_C       25.0f

/* ---------------------------------------------------------------------------
 * 底层 I2C 读写
 * ------------------------------------------------------------------------- */
static HAL_StatusTypeDef qmi_write(uint8_t reg, uint8_t val)
{
    return HAL_I2C_Mem_Write(&hi2c2, (uint16_t)(s_addr << 1), reg,
                             I2C_MEMADD_SIZE_8BIT, &val, 1, 100);
}

static HAL_StatusTypeDef qmi_read(uint8_t reg, uint8_t *buf, uint16_t len)
{
    return HAL_I2C_Mem_Read(&hi2c2, (uint16_t)(s_addr << 1), reg,
                            I2C_MEMADD_SIZE_8BIT, buf, len, 100);
}

/* ---------------------------------------------------------------------------
 * 互斥锁
 * ------------------------------------------------------------------------- */
void imu_lock(void)
{
    if (s_lock != NULL) {
        (void)xSemaphoreTake(s_lock, portMAX_DELAY);
    }
}

void imu_unlock(void)
{
    if (s_lock != NULL) {
        (void)xSemaphoreGive(s_lock);
    }
}

/* ---------------------------------------------------------------------------
 * 初始化
 * ------------------------------------------------------------------------- */
int imu_init(void)
{
    uint8_t id = 0;
    uint8_t addrs[2] = { QMI8658_ADDR, QMI8658_ADDR_ALT };
    uint8_t found = 0;

    memset(&g_imu_data, 0, sizeof(g_imu_data));
    memset(&g_attitude, 0, sizeof(g_attitude));
    memset(g_gyro_bias, 0, sizeof(g_gyro_bias));
    g_imu_ready = 0;

    /* 互斥锁：用递归锁没必要，普通互斥即可 */
    if (s_lock == NULL) {
        s_lock = xSemaphoreCreateMutex();
    }

    /* 逐个地址探测 WHO_AM_I */
    for (int i = 0; i < 2; ++i) {
        s_addr = addrs[i];
        if (HAL_I2C_IsDeviceReady(&hi2c2, (uint16_t)(s_addr << 1), 3, 20) != HAL_OK) {
            continue;
        }
        if (qmi_read(QMI_REG_WHO_AM_I, &id, 1) == HAL_OK && id == QMI_WHO_AM_I_VALUE) {
            found = 1;
            console_printf("[IMU] QMI8658 found at 0x%02X, id=0x%02X\r\n",
                           (unsigned)s_addr, (unsigned)id);
            break;
        }
    }

    if (!found) {
        console_printf("[IMU] QMI8658 NOT found on I2C2 (tried 0x6A, 0x6B)\r\n");
        return -1;
    }

    /* 软复位 */
    (void)qmi_write(QMI_REG_RESET, 0xB0u);
    vTaskDelay(pdMS_TO_TICKS(20));

    /* CTRL1：地址自动递增 + 中断引脚使能 */
    (void)qmi_write(QMI_REG_CTRL1, QMI_CTRL1_VALUE);

    /* CTRL2：±8g，250Hz → 4096 LSB/g */
    (void)qmi_write(QMI_REG_CTRL2, QMI_CTRL2_VALUE);

    /* CTRL3：±1024dps，250Hz → 32 LSB/(°/s) */
    (void)qmi_write(QMI_REG_CTRL3, QMI_CTRL3_VALUE);

    /* CTRL5：低通滤波关闭，默认值 */
    (void)qmi_write(QMI_REG_CTRL5, 0x00u);

    /* CTRL7：清使能 */
    (void)qmi_write(QMI_REG_CTRL7, 0x00u);

    /* CTRL8：特殊设置 */
    (void)qmi_write(QMI_REG_CTRL8, QMI_CTRL8_DEFAULT);

    /* CTRL7：使能加速度 + 陀螺 */
    (void)qmi_write(QMI_REG_CTRL7, QMI_CTRL7_ACC_GYR_EN);

    vTaskDelay(pdMS_TO_TICKS(50));

    madgwick_init(&s_filter);

    console_printf("[IMU] init ok, ±8g / ±1024dps @ 250Hz\r\n");
    return 0;
}

/* ---------------------------------------------------------------------------
 * 读取
 *
 * QMI8658 的输出寄存器连续排列（0x35 起）：
 *   Ax_L Ax_H Ay_L Ay_H Az_L Az_H Gx_L Gx_H Gy_L Gy_H Gz_L Gz_H
 * 一次 burst 读 12 字节即可拿到加速度 + 陀螺。
 * 温度在 0x33（单独 2 字节）。
 * ------------------------------------------------------------------------- */
int imu_read_6axis(ImuRaw6Axis *raw)
{
    uint8_t buf[12];
    uint8_t tbuf[2];

    if (raw == NULL) {
        return -1;
    }

    if (qmi_read(QMI_REG_AX_L, buf, 12) != HAL_OK) {
        return -1;
    }

    raw->accel[0] = (int16_t)((uint16_t)buf[0]  | ((uint16_t)buf[1]  << 8));
    raw->accel[1] = (int16_t)((uint16_t)buf[2]  | ((uint16_t)buf[3]  << 8));
    raw->accel[2] = (int16_t)((uint16_t)buf[4]  | ((uint16_t)buf[5]  << 8));
    raw->gyro[0]  = (int16_t)((uint16_t)buf[6]  | ((uint16_t)buf[7]  << 8));
    raw->gyro[1]  = (int16_t)((uint16_t)buf[8]  | ((uint16_t)buf[9]  << 8));
    raw->gyro[2]  = (int16_t)((uint16_t)buf[10] | ((uint16_t)buf[11] << 8));

    if (qmi_read(QMI_REG_TEMP_L, tbuf, 2) == HAL_OK) {
        raw->temp = (int16_t)((uint16_t)tbuf[0] | ((uint16_t)tbuf[1] << 8));
    } else {
        raw->temp = 0;
    }

    return 0;
}

void imu_read_physical(float accel_mps2[3], float gyro_dps[3])
{
    ImuRaw6Axis raw;

    if (imu_read_6axis(&raw) != 0) {
        accel_mps2[0] = accel_mps2[1] = accel_mps2[2] = 0.0f;
        gyro_dps[0] = gyro_dps[1] = gyro_dps[2] = 0.0f;
        return;
    }

    accel_mps2[0] = (float)raw.accel[0] / ACCEL_LSB_PER_G * GRAVITY_MSS;
    accel_mps2[1] = (float)raw.accel[1] / ACCEL_LSB_PER_G * GRAVITY_MSS;
    accel_mps2[2] = (float)raw.accel[2] / ACCEL_LSB_PER_G * GRAVITY_MSS;

    gyro_dps[0] = (float)(raw.gyro[0] - g_gyro_bias[0]) / GYRO_LSB_PER_DPS;
    gyro_dps[1] = (float)(raw.gyro[1] - g_gyro_bias[1]) / GYRO_LSB_PER_DPS;
    gyro_dps[2] = (float)(raw.gyro[2] - g_gyro_bias[2]) / GYRO_LSB_PER_DPS;
}

/* ---------------------------------------------------------------------------
 * 陀螺零偏标定
 * ------------------------------------------------------------------------- */
void imu_calibrate_gyro(void)
{
    int32_t sum[3] = {0, 0, 0};
    ImuRaw6Axis raw;
    int got = 0;

    console_printf("[IMU] gyro calibrating, keep robot STILL...\r\n");

    for (int i = 0; i < GYRO_CALIB_SAMPLES; ++i) {
        /* 逐样本加锁，而不是整个循环加锁：
         *   - 整个循环加锁（250 × 4ms = 1 秒）会把 imu 任务挡在锁外整整一秒，
         *     姿态积分断档；
         *   - 不加锁则 imu 任务与本函数同时进 HAL_I2C_Mem_Read，后到的那个拿到
         *     HAL_BUSY，白白丢样本。
         * 逐样本加锁只占用一次 I2C 传输的时间（约 200µs），两边都不丢。 */
        imu_lock();
        int rc = imu_read_6axis(&raw);
        imu_unlock();

        if (rc == 0) {
            sum[0] += raw.gyro[0];
            sum[1] += raw.gyro[1];
            sum[2] += raw.gyro[2];
            got++;
        }
        vTaskDelay(pdMS_TO_TICKS(4));
    }

    if (got > 0) {
        g_gyro_bias[0] = (int16_t)(sum[0] / got);
        g_gyro_bias[1] = (int16_t)(sum[1] / got);
        g_gyro_bias[2] = (int16_t)(sum[2] / got);
    }

    console_printf("[IMU] gyro bias = %d, %d, %d (n=%d)\r\n",
                   g_gyro_bias[0], g_gyro_bias[1], g_gyro_bias[2], got);
}

/* ---------------------------------------------------------------------------
 * Madgwick AHRS（6 轴版本）
 *
 * 与 prj 的公式完全相同，只是去掉了磁力计修正项：
 * 没有磁力计时 hx/hy/_2bx/_2bz 全部退化为 0，梯度项只剩加速度部分。
 * 这样 yaw 只靠陀螺积分，会缓慢漂移 —— 由 ROS2 的 EKF 融合轮速修正。
 * ------------------------------------------------------------------------- */
static float inv_sqrt(float x)
{
    return 1.0f / sqrtf(x);
}

void madgwick_init(Madgwick *m)
{
    m->q0 = 1.0f;
    m->q1 = 0.0f;
    m->q2 = 0.0f;
    m->q3 = 0.0f;
}

void madgwick_update(Madgwick *m,
                     float gx, float gy, float gz,
                     float ax, float ay, float az,
                     float dt)
{
    float q0 = m->q0, q1 = m->q1, q2 = m->q2, q3 = m->q3;
    float recip_norm;
    float s0, s1, s2, s3;
    float q_dot1, q_dot2, q_dot3, q_dot4;

    /* 陀螺积分 */
    q_dot1 = 0.5f * (-q1 * gx - q2 * gy - q3 * gz);
    q_dot2 = 0.5f * ( q0 * gx + q2 * gz - q3 * gy);
    q_dot3 = 0.5f * ( q0 * gy - q1 * gz + q3 * gx);
    q_dot4 = 0.5f * ( q0 * gz + q1 * gy - q2 * gx);

    /* 加速度修正（无磁力计） */
    if (!((ax == 0.0f) && (ay == 0.0f) && (az == 0.0f))) {
        float _2q0, _2q1, _2q2, _2q3;
        float _2q0q2, _2q2q3;
        float q0q0, q0q1, q0q2, q0q3;
        float q1q1, q1q2, q1q3, q2q2, q2q3, q3q3;

        recip_norm = inv_sqrt(ax * ax + ay * ay + az * az);
        ax *= recip_norm;
        ay *= recip_norm;
        az *= recip_norm;

        _2q0 = 2.0f * q0;
        _2q1 = 2.0f * q1;
        _2q2 = 2.0f * q2;
        _2q3 = 2.0f * q3;
        _2q0q2 = _2q0 * q2;
        _2q2q3 = _2q2 * q3;
        q0q0 = q0 * q0; q0q1 = q0 * q1; q0q2 = q0 * q2; q0q3 = q0 * q3;
        q1q1 = q1 * q1; q1q2 = q1 * q2; q1q3 = q1 * q3;
        q2q2 = q2 * q2; q2q3 = q2 * q3; q3q3 = q3 * q3;
        (void)q0q0; (void)q0q3; (void)q1q2;
        (void)q0q2; (void)q2q3; (void)q3q3;

        /* 梯度下降：只剩重力方向约束 */
        s0 = -_2q2 * (2.0f * q1q3 - _2q0q2 - ax)
             +  _2q1 * (2.0f * q0q1 + _2q2q3 - ay);
        s1 =  _2q3 * (2.0f * q1q3 - _2q0q2 - ax)
             +  _2q0 * (2.0f * q0q1 + _2q2q3 - ay)
             - 4.0f * q1 * (1.0f - 2.0f * q1q1 - 2.0f * q2q2 - az);
        s2 = -_2q0 * (2.0f * q1q3 - _2q0q2 - ax)
             +  _2q3 * (2.0f * q0q1 + _2q2q3 - ay)
             - 4.0f * q2 * (1.0f - 2.0f * q1q1 - 2.0f * q2q2 - az);
        s3 =  _2q1 * (2.0f * q1q3 - _2q0q2 - ax)
             +  _2q2 * (2.0f * q0q1 + _2q2q3 - ay);

        recip_norm = inv_sqrt(s0 * s0 + s1 * s1 + s2 * s2 + s3 * s3);
        s0 *= recip_norm;
        s1 *= recip_norm;
        s2 *= recip_norm;
        s3 *= recip_norm;

        q_dot1 -= MADGWICK_BETA * s0;
        q_dot2 -= MADGWICK_BETA * s1;
        q_dot3 -= MADGWICK_BETA * s2;
        q_dot4 -= MADGWICK_BETA * s3;
    }

    q0 += q_dot1 * dt;
    q1 += q_dot2 * dt;
    q2 += q_dot3 * dt;
    q3 += q_dot4 * dt;

    recip_norm = inv_sqrt(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
    m->q0 = q0 * recip_norm;
    m->q1 = q1 * recip_norm;
    m->q2 = q2 * recip_norm;
    m->q3 = q3 * recip_norm;
}

void madgwick_get_attitude(const Madgwick *m, Attitude *a)
{
    float q0 = m->q0, q1 = m->q1, q2 = m->q2, q3 = m->q3;

    a->roll  = atan2f(2.0f * (q0 * q1 + q2 * q3),
                      1.0f - 2.0f * (q1 * q1 + q2 * q2)) * 57.2957795f;
    a->pitch = asinf(2.0f * (q0 * q2 - q3 * q1)) * 57.2957795f;
    a->yaw   = atan2f(2.0f * (q0 * q3 + q1 * q2),
                      1.0f - 2.0f * (q2 * q2 + q3 * q3)) * 57.2957795f;

    /* 限幅，防止 asinf 因数值误差返回 NaN */
    if (a->pitch >  90.0f) a->pitch =  90.0f;
    if (a->pitch < -90.0f) a->pitch = -90.0f;
}

/* ---------------------------------------------------------------------------
 * imu 任务体（由 app_tasks.c 调用）
 * ------------------------------------------------------------------------- */
void imu_task_step(void)
{
    ImuRaw6Axis raw;
    float acc[3], gyr[3];

    if (!g_imu_ready) {
        return;
    }

    if (imu_read_6axis(&raw) != 0) {
        return;
    }

    /* 机体系换算：加速度转 m/s²、陀螺转 °/s 并去零偏 */
    acc[0] = (float)raw.accel[0] / ACCEL_LSB_PER_G * GRAVITY_MSS;
    acc[1] = (float)raw.accel[1] / ACCEL_LSB_PER_G * GRAVITY_MSS;
    acc[2] = (float)raw.accel[2] / ACCEL_LSB_PER_G * GRAVITY_MSS;

    gyr[0] = (float)(raw.gyro[0] - g_gyro_bias[0]) / GYRO_LSB_PER_DPS;
    gyr[1] = (float)(raw.gyro[1] - g_gyro_bias[1]) / GYRO_LSB_PER_DPS;
    gyr[2] = (float)(raw.gyro[2] - g_gyro_bias[2]) / GYRO_LSB_PER_DPS;

    /* Madgwick 用 rad/s */
    madgwick_update(&s_filter,
                    gyr[0] * DEG2RAD, gyr[1] * DEG2RAD, gyr[2] * DEG2RAD,
                    acc[0], acc[1], acc[2],
                    1.0f / MADGWICK_SAMPLE_HZ);

    /* 写全局状态（加锁，cantx 任务会读） */
    imu_lock();
    g_imu_data.accel[0] = raw.accel[0];
    g_imu_data.accel[1] = raw.accel[1];
    g_imu_data.accel[2] = raw.accel[2];
    g_imu_data.gyro[0]  = (int16_t)(raw.gyro[0] - g_gyro_bias[0]);
    g_imu_data.gyro[1]  = (int16_t)(raw.gyro[1] - g_gyro_bias[1]);
    g_imu_data.gyro[2]  = (int16_t)(raw.gyro[2] - g_gyro_bias[2]);
    g_imu_data.temp     = raw.temp;
    madgwick_get_attitude(&s_filter, &g_attitude);
    imu_unlock();
}