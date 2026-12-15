#ifndef __IMU_H__
#define __IMU_H__

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

// QMI8658 6 轴 IMU，I2C2 (PB10/PB11)
// SA0 接地 = 0x6A，接高 = 0x6B；上电后依次探测
#define QMI8658_I2C_ADDR_A	(0x6A << 1)
#define QMI8658_I2C_ADDR_B	(0x6B << 1)

// QMI8658 寄存器
#define QMI8658_WHO_AM_I	0x00
#define QMI8658_WHO_AM_I_VAL	0x05
#define QMI8658_CTRL1		0x02
#define QMI8658_CTRL2		0x03
#define QMI8658_CTRL3		0x04
#define QMI8658_CTRL5		0x06
#define QMI8658_CTRL7		0x08
#define QMI8658_CTRL8		0x09
#define QMI8658_RESET		0x60
#define QMI8658_TEMP_L		0x33
#define QMI8658_AX_L		0x35	// accel(6) + gyro(6) 连续 12 字节

// QMI8658 量程换算（芯片原始 LSB）
#define QMI_ACCEL_LSB_PER_G	4096.0f		// ±8 g
#define QMI_GYRO_LSB_PER_DPS	32.0f		// ±1024 °/s

// 上位机协议量纲：保持与 prj(MPU9250 ±4g / ±500dps) 一致
#define ACCEL_SCALE_4G		8192.0f		// LSB/g
#define GYRO_SCALE_500DPS	65.536f		// LSB/(°/s)

// QMI8658 temperature is raw/256 + 25 °C; protocol exports centi-degrees.
#define TEMP_SLOPE		333.87f
#define TEMP_OFFSET		21.0f

// 磁力计读取周期（QMI8658 无磁力计，此宏只用于对齐 prj 的 vIMUAcquireTask）
#define MAG_READ_MS		50

// 一次 burst 读出的原始数据；accel/gyro 均转换为原项目兼容 counts。
typedef struct {
	int16_t	accel[3];	// raw ADC: ax, ay, az
	int16_t	temp;		// legacy-compatible raw counts
	int16_t	temp_centi_c;	// QMI temperature in 0.01 °C
	int16_t	gyro[3];	// raw ADC: gx, gy, gz
} ImuRaw6Axis;

typedef struct {
	int16_t	mag[3];		// 预留，QMI8658 无磁力计
} ImuRawMag;

// 传感器数据（机体坐标系）
typedef struct {
	int16_t	accel[3];	// prj 等价 raw ADC
	int16_t	gyro[3];	// prj 等价 raw ADC
	int16_t	mag[3];		// 无磁力计时为 0
	int16_t	temp;		// legacy-compatible raw counts
	int16_t	temp_centi_c;	// QMI temperature in 0.01 °C
} ImuData;

// --- 公共接口（只做采集，不做姿态融合；融合在 RK3588/ROS2 侧） ---

// 初始化 QMI8658（自动探测 0x6A/0x6B）。成功返回 0。
int imu_init(void);

// 静止采集 250 次陀螺零偏（约 1s）。
void imu_calibrate_gyro(void);

// 连续读 accel + temp + gyro，并换算为 prj 等价 counts。
int imu_read_6axis(ImuRaw6Axis *raw);

// Copy task-shared IMU state while holding the existing acquisition mutex.
void imu_copy_snapshot(ImuData *out);

// QMI8658 无磁力计，固定返回 -1。
int imu_read_mag(ImuRawMag *raw);

// --- 全局状态（CAN 遥测/OLED/调试用） ---

extern ImuData	g_imu_data;
extern uint8_t	g_imu_ready;		// init + 首次读取成功后置 1
extern uint8_t	g_mag_available;	// QMI8658 固定为 0
extern int16_t	g_gyro_bias[3];		// prj 等价 counts 的零偏

#ifdef __cplusplus
}
#endif

#endif /* __IMU_H__ */