#include "oled.h"
#include "main.h"
#include "spi.h"
#include "motor.h"
#include "imu.h"
#include "can_protocol.h"
#include "u8g2.h"
#include <stdio.h>

// SSD1306 128x64，4 线 SPI
// SCK  PB13 / MOSI PC3 / CS PD12 / DC PD13 / RES PD14 / BLK PD11
static u8g2_t s_u8g2;

// DWT 微秒延时（U8g2 复位/命令间隔用）
static void oled_delay_us(uint32_t us)
{
	uint32_t start = DWT->CYCCNT;
	uint32_t ticks = us * (SystemCoreClock / 1000000UL);
	while ((DWT->CYCCNT - start) < ticks) {
	}
}

// U8g2 字节通道：硬件 SPI2
static uint8_t u8x8_byte_stm32_spi(u8x8_t *u8x8, uint8_t msg,
				   uint8_t arg_int, void *arg_ptr)
{
	(void)u8x8;

	switch (msg) {
	case U8X8_MSG_BYTE_INIT:
		HAL_GPIO_WritePin(LCD_CS_GPIO_Port, LCD_CS_Pin, GPIO_PIN_SET);
		HAL_GPIO_WritePin(LCD_DC_GPIO_Port, LCD_DC_Pin, GPIO_PIN_RESET);
		break;

	case U8X8_MSG_BYTE_START_TRANSFER:
		HAL_GPIO_WritePin(LCD_CS_GPIO_Port, LCD_CS_Pin, GPIO_PIN_RESET);
		break;

	case U8X8_MSG_BYTE_END_TRANSFER:
		HAL_GPIO_WritePin(LCD_CS_GPIO_Port, LCD_CS_Pin, GPIO_PIN_SET);
		break;

	case U8X8_MSG_BYTE_SET_DC:
		HAL_GPIO_WritePin(LCD_DC_GPIO_Port, LCD_DC_Pin,
				  arg_int ? GPIO_PIN_SET : GPIO_PIN_RESET);
		break;

	case U8X8_MSG_BYTE_SEND:
		if (arg_int > 0)
			HAL_SPI_Transmit(&hspi2, (uint8_t *)arg_ptr, arg_int, 100);
		break;

	default:
		return 0;
	}
	return 1;
}

// U8g2 GPIO/延时通道
static uint8_t u8x8_gpio_delay_stm32(u8x8_t *u8x8, uint8_t msg,
				     uint8_t arg_int, void *arg_ptr)
{
	(void)u8x8;
	(void)arg_ptr;

	switch (msg) {
	case U8X8_MSG_GPIO_AND_DELAY_INIT:
		HAL_GPIO_WritePin(LCD_BLK_GPIO_Port, LCD_BLK_Pin, GPIO_PIN_SET);
		HAL_GPIO_WritePin(LCD_CS_GPIO_Port, LCD_CS_Pin, GPIO_PIN_SET);
		HAL_GPIO_WritePin(LCD_DC_GPIO_Port, LCD_DC_Pin, GPIO_PIN_RESET);
		HAL_GPIO_WritePin(LCD_RES_GPIO_Port, LCD_RES_Pin, GPIO_PIN_SET);
		break;

	case U8X8_MSG_GPIO_RESET:
		HAL_GPIO_WritePin(LCD_RES_GPIO_Port, LCD_RES_Pin,
				  arg_int ? GPIO_PIN_SET : GPIO_PIN_RESET);
		break;

	case U8X8_MSG_GPIO_CS:
		HAL_GPIO_WritePin(LCD_CS_GPIO_Port, LCD_CS_Pin,
				  arg_int ? GPIO_PIN_SET : GPIO_PIN_RESET);
		break;

	case U8X8_MSG_GPIO_DC:
		HAL_GPIO_WritePin(LCD_DC_GPIO_Port, LCD_DC_Pin,
				  arg_int ? GPIO_PIN_SET : GPIO_PIN_RESET);
		break;

	case U8X8_MSG_DELAY_MILLI:
		HAL_Delay(arg_int);
		break;

	case U8X8_MSG_DELAY_10MICRO:
		oled_delay_us((uint32_t)arg_int * 10U);
		break;

	case U8X8_MSG_DELAY_100NANO:
	case U8X8_MSG_DELAY_NANO:
		__NOP();
		break;

	default:
		return 0;
	}
	return 1;
}

void oled_init(void)
{
	// DWT 作为微秒延时基准
	CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
	DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

	HAL_GPIO_WritePin(LCD_BLK_GPIO_Port, LCD_BLK_Pin, GPIO_PIN_SET);
	HAL_GPIO_WritePin(LCD_CS_GPIO_Port, LCD_CS_Pin, GPIO_PIN_SET);
	HAL_GPIO_WritePin(LCD_DC_GPIO_Port, LCD_DC_Pin, GPIO_PIN_RESET);
	HAL_GPIO_WritePin(LCD_RES_GPIO_Port, LCD_RES_Pin, GPIO_PIN_SET);

	u8g2_Setup_ssd1306_128x64_noname_f(&s_u8g2, U8G2_R0,
					   u8x8_byte_stm32_spi,
					   u8x8_gpio_delay_stm32);
	u8g2_InitDisplay(&s_u8g2);
	u8g2_SetPowerSave(&s_u8g2, 0);

	u8g2_ClearBuffer(&s_u8g2);
	u8g2_SetFont(&s_u8g2, u8g2_font_6x10_tf);
	u8g2_DrawStr(&s_u8g2, 0, 12, "STM32F407 ROS");
	u8g2_DrawStr(&s_u8g2, 0, 26, "U8g2 SSD1306");
	u8g2_DrawStr(&s_u8g2, 0, 40, "Booting...");
	u8g2_SendBuffer(&s_u8g2);
}

/* Send the whole 128x64 frame in one CS-low transaction (horizontal
 * addressing window 0..127 x page 0..7). u8g2_SendBuffer emits eight separate
 * per-page transactions which visibly tears/flickers at 2 Hz; a single frame
 * write keeps the panel update contiguous. */
static void oled_send_full_frame(const uint8_t *buf)
{
	static const uint8_t window_cmds[] = {
		0x21, 0x00, 0x7F,   /* column address range 0..127 */
		0x22, 0x00, 0x07,   /* page address range 0..7 */
	};
	HAL_GPIO_WritePin(LCD_CS_GPIO_Port, LCD_CS_Pin, GPIO_PIN_RESET);
	HAL_GPIO_WritePin(LCD_DC_GPIO_Port, LCD_DC_Pin, GPIO_PIN_RESET);
	(void)HAL_SPI_Transmit(&hspi2, (uint8_t *)window_cmds, sizeof(window_cmds), 100);
	HAL_GPIO_WritePin(LCD_DC_GPIO_Port, LCD_DC_Pin, GPIO_PIN_SET);
	(void)HAL_SPI_Transmit(&hspi2, (uint8_t *)buf, 1024, 100);
	HAL_GPIO_WritePin(LCD_CS_GPIO_Port, LCD_CS_Pin, GPIO_PIN_SET);
}

void oled_update(void)
{
	Motor right, left;
	motor_control_copy_state(MOTOR_M1_RB, &right);
	motor_control_copy_state(MOTOR_M2_LB, &left);
	char line[24];

	/* Static dashboard: redraw only when a displayed value changes so the
	 * screen does not continuously repaint/tear. */
	static int16_t last_r = 0x7FFF, last_l = 0x7FFF;
	static int last_t10 = 0x7FFFFFFF;
	static uint8_t last_ready = 0x3F, last_flags = 0xFF;
	int t10 = -1000;
	if (g_imu_ready) {
		ImuData imu_snapshot;
		imu_copy_snapshot(&imu_snapshot);
		t10 = imu_snapshot.temp_centi_c / 10;
	}
	uint8_t flags = can_get_status_flags();
	if (right.actual_speed == last_r && left.actual_speed == last_l &&
	    t10 == last_t10 && g_imu_ready == last_ready && flags == last_flags)
		return;
	last_r = right.actual_speed; last_l = left.actual_speed;
	last_t10 = t10; last_ready = g_imu_ready; last_flags = flags;

	u8g2_ClearBuffer(&s_u8g2);
	u8g2_SetFont(&s_u8g2, u8g2_font_6x10_tf);

	u8g2_DrawStr(&s_u8g2, 0, 10, "STM32F407 ROS");

	snprintf(line, sizeof(line), "M1 R:%5d mm/s", right.actual_speed);
	u8g2_DrawStr(&s_u8g2, 0, 22, line);

	snprintf(line, sizeof(line), "M2 L:%5d mm/s", left.actual_speed);
	u8g2_DrawStr(&s_u8g2, 0, 34, line);

	if (g_imu_ready) {
		snprintf(line, sizeof(line), "IMU:OK  %d.%d C", t10 / 10, t10 % 10);
	} else {
		snprintf(line, sizeof(line), "IMU:--");
	}
	u8g2_DrawStr(&s_u8g2, 0, 46, line);

	snprintf(line, sizeof(line), "CAN:%s E:%d",
		 (flags & SYS_FLAG_ESTOP) ? "STOP" : "OK",
		 (flags & SYS_FLAG_FAULT) ? 1 : 0);
	u8g2_DrawStr(&s_u8g2, 0, 58, line);

	oled_send_full_frame(s_u8g2.tile_buf_ptr);
}
