#include "imu.h"
#include "i2c.h"
#include "rtt_debug.h"
#include "FreeRTOS.h"
#include "task.h"
#include "cmsis_os.h"
#include <math.h>
#include <string.h>

extern I2C_HandleTypeDef hi2c2;
extern osMutexId_t imu_mutexHandle;

// --- 全局状态 ---
ImuData g_imu_data;
uint8_t g_imu_ready;
uint8_t g_mag_available; // QMI8658 无磁力计，恒为 0
int16_t g_gyro_bias[3];

static uint16_t s_addr = QMI8658_I2C_ADDR_A; // HAL 已左移的地址

// --- 底层 I2C ---

/* Bounded timeout (10 ms): a 14-byte burst at 400 kHz takes ~0.4 ms; a stuck
 * bus must not stall the 250 Hz task for the 100 ms HAL default. */
#define IMU_I2C_TIMEOUT_MS 10u

static HAL_StatusTypeDef qmi_write(uint8_t reg, uint8_t val)
{
	return HAL_I2C_Mem_Write(&hi2c2, s_addr, reg,
							 I2C_MEMADD_SIZE_8BIT, &val, 1, IMU_I2C_TIMEOUT_MS);
}

static HAL_StatusTypeDef qmi_read(uint8_t reg, uint8_t *buf, uint16_t len)
{
	return HAL_I2C_Mem_Read(&hi2c2, s_addr, reg,
							I2C_MEMADD_SIZE_8BIT, buf, len, IMU_I2C_TIMEOUT_MS);
}

// 写后立即读回校验
static int qmi_write_verify(uint8_t reg, uint8_t val)
{
	uint8_t readback = 0;

	if (qmi_write(reg, val) != HAL_OK ||
		qmi_read(reg, &readback, 1) != HAL_OK || readback != val)
	{
		RTT_ERR("[IMU] reg 0x%02X write/readback failed: 0x%02X != 0x%02X\n",
				reg, readback, val);
		return -1;
	}
	return 0;
}

static int16_t clamp_i16(int32_t v)
{
	if (v > INT16_MAX)
		return INT16_MAX;
	if (v < INT16_MIN)
		return INT16_MIN;
	return (int16_t)v;
}

// 0x33 TEMP_L/H + 0x35..0x40 accel/gyro，共 14 字节连续读
static void parse_14(const uint8_t *buf, ImuRaw6Axis *raw)
{
	int16_t qmi_temp = (int16_t)((uint16_t)buf[0] | ((uint16_t)buf[1] << 8));

	int16_t ax = (int16_t)((uint16_t)buf[2] | ((uint16_t)buf[3] << 8));
	int16_t ay = (int16_t)((uint16_t)buf[4] | ((uint16_t)buf[5] << 8));
	int16_t az = (int16_t)((uint16_t)buf[6] | ((uint16_t)buf[7] << 8));
	int16_t gx = (int16_t)((uint16_t)buf[8] | ((uint16_t)buf[9] << 8));
	int16_t gy = (int16_t)((uint16_t)buf[10] | ((uint16_t)buf[11] << 8));
	int16_t gz = (int16_t)((uint16_t)buf[12] | ((uint16_t)buf[13] << 8));

	// QMI ±8g (4096 LSB/g) → prj ±4g 等价 counts (8192 LSB/g)：×2
	raw->accel[0] = clamp_i16((int32_t)ax * 2);
	raw->accel[1] = clamp_i16((int32_t)ay * 2);
	raw->accel[2] = clamp_i16((int32_t)az * 2);

	// QMI ±1024dps (32 LSB/dps) → prj ±500dps 等价 counts (65.536 LSB/dps)：×2.048
	raw->gyro[0] = clamp_i16(((int32_t)gx * 2048) / 1000);
	raw->gyro[1] = clamp_i16(((int32_t)gy * 2048) / 1000);
	raw->gyro[2] = clamp_i16(((int32_t)gz * 2048) / 1000);

	// 温度：QMI raw/256 + 25°C → prj 等价 counts（host 按 /333.87 + 21 解码）
	float temperature_c = (float)qmi_temp / 256.0f + 25.0f;
	raw->temp = clamp_i16((int32_t)((temperature_c - TEMP_OFFSET) * TEMP_SLOPE));
	raw->temp_centi_c = clamp_i16((int32_t)(temperature_c * 100.0f));
}

// --- 初始化 ---

int imu_init(void)
{
	static const uint16_t addrs[2] = {QMI8658_I2C_ADDR_A, QMI8658_I2C_ADDR_B};
	uint8_t id = 0;
	uint8_t found = 0;

	g_imu_ready = 0;
	g_mag_available = 0;
	memset(&g_imu_data, 0, sizeof(g_imu_data));
	memset(g_gyro_bias, 0, sizeof(g_gyro_bias));

	// 依次探测 0x6A / 0x6B，只有 WHO_AM_I 匹配才允许配置
	for (int i = 0; i < 2; i++)
	{
		s_addr = addrs[i];
		if (HAL_I2C_IsDeviceReady(&hi2c2, s_addr, 3, 20) != HAL_OK)
			continue;
		if (qmi_read(QMI8658_WHO_AM_I, &id, 1) == HAL_OK &&
			id == QMI8658_WHO_AM_I_VAL)
		{
			found = 1;
			RTT_INF("[IMU] QMI8658 found at 0x%02X, id=0x%02X\n",
					s_addr >> 1, id);
			break;
		}
	}
	if (!found)
	{
		RTT_ERR("[IMU] QMI8658 NOT found on I2C2 (tried 0x6A, 0x6B)\n");
		return -1;
	}

	// 软复位
	if (qmi_write(QMI8658_RESET, 0xB0) != HAL_OK)
	{
		RTT_ERR("[IMU] soft reset write failed\n");
		return -1;
	}
	HAL_Delay(20);

	// CTRL1: 地址自增；CTRL2: ±8g @ 250Hz；CTRL3: ±1024dps @ 250Hz
	if (qmi_write_verify(QMI8658_CTRL1, 0x78) != 0 ||
		qmi_write_verify(QMI8658_CTRL2, 0x25) != 0 ||
		qmi_write_verify(QMI8658_CTRL3, 0x65) != 0 ||
		qmi_write_verify(QMI8658_CTRL5, 0x00) != 0 ||
		qmi_write_verify(QMI8658_CTRL7, 0x00) != 0 ||
		qmi_write_verify(QMI8658_CTRL8, 0xC0) != 0 ||
		qmi_write_verify(QMI8658_CTRL7, 0x03) != 0)
	{
		return -1;
	}
	HAL_Delay(50);

	if (qmi_read(QMI8658_WHO_AM_I, &id, 1) != HAL_OK ||
		id != QMI8658_WHO_AM_I_VAL)
	{
		RTT_ERR("[IMU] identity lost after configuration\n");
		return -1;
	}

	g_imu_ready = 1;
	RTT_INF("[IMU] Init complete. QMI8658 ±8g/±1024dps @250Hz, blocking read.\n");
	return 0;
}

// --- 陀螺零偏标定（启动阶段，调度器未运行，使用阻塞读） ---

void imu_calibrate_gyro(void)
{
#define CALIB_SAMPLES 200 // 1s @200Hz
#define CALIB_DISCARD 30  // 丢弃前 150ms

	ImuRaw6Axis raw;
	int32_t sum[3] = {0, 0, 0};
	int valid = 0;

	RTT_INF("[IMU] Gyro calibration (keep robot still)...\n");

	for (int i = 0; i < CALIB_SAMPLES + CALIB_DISCARD; i++)
	{
		if (imu_read_6axis(&raw) != 0)
			continue;

		if (i < CALIB_DISCARD)
		{
			HAL_Delay(4);
			continue;
		}

		sum[0] += raw.gyro[0];
		sum[1] += raw.gyro[1];
		sum[2] += raw.gyro[2];
		valid++;

		HAL_Delay(4); // 4ms → 250Hz
	}

	if (valid < 50)
	{
		RTT_ERR("[IMU] Calibration FAILED (%d samples), bias left at 0\n", valid);
		return;
	}

	g_gyro_bias[0] = (int16_t)(sum[0] / valid);
	g_gyro_bias[1] = (int16_t)(sum[1] / valid);
	g_gyro_bias[2] = (int16_t)(sum[2] / valid);

	RTT_INF("[IMU] Gyro bias (prj raw): X=%d Y=%d Z=%d (%d samples)\n",
			g_gyro_bias[0], g_gyro_bias[1], g_gyro_bias[2], valid);
}

void imu_copy_snapshot(ImuData *out)
{
	if (out == NULL) return;
	if (imu_mutexHandle != NULL)
		(void)osMutexAcquire(imu_mutexHandle, osWaitForever);
	*out = g_imu_data;
	if (imu_mutexHandle != NULL)
		(void)osMutexRelease(imu_mutexHandle);
}

// --- 阻塞读取（任务/初始化/标定共用；不使用 DMA/中断，便于复现） ---

static void imu_i2c_bus_recover(void)
{
	/* Bounded recovery: only called outside ISR and only when the HAL reports
	 * an error/BUSY. No unbounded retry loop in task context. */
	(void)HAL_I2C_DeInit(&hi2c2);
	MX_I2C2_Init();
}

int imu_read_6axis(ImuRaw6Axis *raw)
{
	uint8_t buf[14];

	if (raw == NULL)
		return -1;

	/* Never enter HAL waiting for BUSY if the bus was left stuck: reset once
	 * and let the next 4ms cycle read instead of blocking the task. */
	if ((hi2c2.State != HAL_I2C_STATE_READY) ||
	    ((hi2c2.Instance->SR2 & I2C_SR2_BUSY) != 0u)) {
		imu_i2c_bus_recover();
		return -1;
	}

	if (qmi_read(QMI8658_TEMP_L, buf, 14) != HAL_OK) {
		imu_i2c_bus_recover();
		return -1;
	}

	parse_14(buf, raw);
	return 0;
}

int imu_read_mag(ImuRawMag *raw)
{
	(void)raw;
	return -1;
}