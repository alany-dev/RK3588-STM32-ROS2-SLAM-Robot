#ifndef __IMU_H__
#define __IMU_H__

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/* ==========================================================================
 * IMU：QMI8658（板载，I2C2，PB10/PB11）+ Madgwick AHRS
 *
 * 与 prj 的差异
 * -------------
 *   prj  ：MPU9250 + AK8963，I2C1（PB6/PB7），有磁力计
 *   本板 ：QMI8658，I2C2（PB10/PB11），**无磁力计**
 *
 * 所以 imu_read_mag() 不存在，Madgwick 只跑 6 轴（无磁力计修正），
 * yaw 会持续漂移。ROS2 侧的航向由 EKF（robot_localization）融合轮式
 * 里程计 + 陀螺来估计，不依赖磁力计。
 *
 * 寄存器地址与量程见 QMI8658reg.h；本文件只暴露"物理量"接口。
 * ========================================================================== */

/* ---------------------------------------------------------------------------
 * 量程与换算系数（QMI8658 出厂默认配置，QMI8658.c 里 config_acc/config_gyro 设置）
 *
 * QMI8658 的加速度量程 ±8g，陀螺 ±2048°/s（由 qmi8658_init 配置决定）。
 * 这些系数在 QMI8658.c 的 read_xyz() 里已经换算成物理量了，
 * 所以本模块拿到的就是 m/s² 和 °/s，不需要再乘系数。
 * ------------------------------------------------------------------------- */

#define GRAVITY_MSS         9.80665f
#define DEG2RAD             0.0174532925f

/* Madgwick 参数 */
#define MADGWICK_BETA       0.1f
#define MADGWICK_SAMPLE_HZ  250.0f      /* imu 任务 4ms 周期 */

/* 陀螺零偏标定采样数（250Hz × 1s = 250 点） */
#define GYRO_CALIB_SAMPLES  250

/* ---------------------------------------------------------------------------
 * 数据结构
 * ------------------------------------------------------------------------- */

/** 原始 ADC 值（6 轴）——用于 CAN 0x203/0x204 遥测，保持与 prj 的帧格式一致 */
typedef struct {
    int16_t accel[3];   /* raw ADC: ax, ay, az */
    int16_t temp;       /* raw temperature */
    int16_t gyro[3];    /* raw ADC: gx, gy, gz */
} ImuRaw6Axis;

/** 机体系下的原始值（芯片→机体的轴向修正已应用） */
typedef struct {
    int16_t accel[3];   /* raw ADC, body frame */
    int16_t gyro[3];    /* raw ADC, body frame */
    int16_t temp;       /* raw ADC */
} ImuData;

/** 欧拉角（度） */
typedef struct {
    float roll;         /* X 轴旋转 */
    float pitch;        /* Y 轴旋转 */
    float yaw;          /* Z 轴旋转（无磁力计时持续漂移） */
} Attitude;

/** Madgwick 四元数状态 */
typedef struct {
    float q0, q1, q2, q3;
} Madgwick;

/* ---------------------------------------------------------------------------
 * 公共 API
 * ------------------------------------------------------------------------- */

/**
 * 初始化 QMI8658。返回 0 成功，-1 失败。
 * 失败时会在 USART1 打印诊断（芯片 ID、I2C 探测结果）。
 */
int imu_init(void);

/**
 * 陀螺零偏标定：采 GYRO_CALIB_SAMPLES 点求均值。
 * **必须在初始化后、上车运动前调用一次**，且调用时车必须静止。
 */
void imu_calibrate_gyro(void);

/**
 * 读取 6 轴原始值（底板系）。返回 0 成功。
 * 每 4ms 调一次（250Hz）。
 */
int imu_read_6axis(ImuRaw6Axis *raw);

/**
 * 读取 6 轴物理量（m/s² 和 °/s），已应用轴向修正与零偏补偿。
 * 供 Madgwick 与云台增稳使用。
 */
void imu_read_physical(float accel_mps2[3], float gyro_dps[3]);

/* --- Madgwick AHRS --- */

void madgwick_init(Madgwick *m);

void madgwick_update(Madgwick *m,
                     float gx, float gy, float gz,   /* rad/s */
                     float ax, float ay, float az,   /* m/s²  */
                     float dt);                      /* seconds */

void madgwick_get_attitude(const Madgwick *m, Attitude *a);

/* --- 全局状态（供 CAN 遥测与云台增稳读取） --- */

extern ImuData  g_imu_data;
extern Attitude g_attitude;
extern uint8_t  g_imu_ready;        /* 初始化 + 首次读取成功后置 1 */
extern int16_t  g_gyro_bias[3];     /* 原始 ADC 陀螺零偏（机体系） */

/** 互斥锁：imu 任务写、cantx 任务读 */
void imu_lock(void);
void imu_unlock(void);

/** 单步采样 + 姿态解算。由 imu 任务每 4ms 调用一次 */
void imu_task_step(void);

#ifdef __cplusplus
}
#endif

#endif /* __IMU_H__ */