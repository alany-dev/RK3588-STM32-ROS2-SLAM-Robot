#ifndef __OLED_H__
#define __OLED_H__

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/* ==========================================================================
 * SSD1306 128x64 单色 OLED，4 线 SPI（写-only）
 *
 * 为什么不搬 U8g2
 * ---------------
 *   TARS 的 Third_Party/U8g2/u8g2_fonts.c 有 31MB，搬过来必须手工裁字库，
 *   且代码不可审查。这里自写最小实现：5x7 点阵（ASCII 0x20..0x7E，95 字符
 *   × 5 字节 = 475B）+ 1KB 全帧缓冲，功能覆盖文本/线/框/反白。
 *
 * 硬件连接（图纸第 2 页 + main.h 现成宏）
 * ---------------------------------------
 *   SCK  PB13  SPI2_SCK    CubeMX 已配
 *   MOSI PC3   SPI2_MOSI   CubeMX 已配
 *   CS   PD12  LCD_CS_Pin
 *   DC   PD13  LCD_DC_Pin
 *   RES  PD14  LCD_RES_Pin
 *   BLK  PD11  LCD_BLK_Pin （高 = 背光开）
 *
 * 面板尺寸
 * --------
 *   图纸只有 DISPLAY 8 脚排针，看不出是 128x64 还是 128x32。默认按 TARS 的
 *   128x64 写；若点亮后发现下半屏花屏/只上半屏正常，把 OLED_HEIGHT 改成 32
 *   重编译即可 —— 初始化序列里的 0xA8(multiplex) 与 0xDA(COM pins) 会跟着变。
 * ========================================================================== */

#define OLED_WIDTH          128
#define OLED_HEIGHT         64
#define OLED_PAGES          (OLED_HEIGHT / 8)
#define OLED_BUF_SIZE       (OLED_WIDTH * OLED_PAGES)

/** 字模尺寸：5x7 字形 + 右侧 1 列间隔 */
#define OLED_FONT_W         6
#define OLED_FONT_H         8

/**
 * 上电初始化。
 *
 * 必须在 MX_SPI2_Init() 之后调用（main.c 的 USER CODE 2 段满足）。
 * 内部会拉低 RES 复位、发完整 SSD1306 初始化序列、清屏并刷新一次。
 */
void oled_init(void);

/** 清空帧缓冲（不影响屏幕，需 oled_refresh() 才可见） */
void oled_clear(void);

/** 把帧缓冲整屏推送到屏上。1024B @ 5.25MHz ≈ 1.6ms */
void oled_refresh(void);

/** 单个像素。坐标越界自动裁剪，不报错 */
void oled_draw_pixel(int16_t x, int16_t y, uint8_t on);

void oled_draw_hline(int16_t x, int16_t y, int16_t w, uint8_t on);
void oled_draw_vline(int16_t x, int16_t y, int16_t h, uint8_t on);
void oled_draw_frame(int16_t x, int16_t y, int16_t w, int16_t h, uint8_t on);
void oled_draw_rect(int16_t x, int16_t y, int16_t w, int16_t h, uint8_t on);

/**
 * 画字符串。
 *
 * @param x     左上角 x
 * @param y     左上角 y（按行对齐更整齐，通常是 8 的倍数）
 * @param s     ASCII 字符串；不支持的字符画成空白
 * @param scale 放大倍数，1 = 6x8 像素，2 = 12x16 像素
 * @return      画完后的 x（方便续画）
 */
int16_t oled_draw_str(int16_t x, int16_t y, const char *s, uint8_t scale);

/**
 * 格式化输出。
 *
 * 注意：**不要在这里用 %f**。虽然工程已加 `-u _printf_float`，但 vsnprintf
 * 的浮点分支要多吃约 300B 栈，OLED 任务栈只有 1024B。用整数拼（见
 * oled_task 里的 fmt_tenths 辅助函数）。
 */
int16_t oled_printf(int16_t x, int16_t y, uint8_t scale, const char *fmt, ...);

/** 对比度 0..255，默认 0xCF */
void oled_set_contrast(uint8_t contrast);

/** 开/关显示（0 时进睡眠，电流 <10µA，画面保留在 RAM 里） */
void oled_set_power(uint8_t on);

/**
 * 启动显示任务（5Hz 刷新，osPriorityLow）。
 *
 * 在 app_tasks_create() 里调用。
 */
void oled_task_start(void);

/**
 * 屏幕页面选择，供 shell 的 `scr` 命令使用。
 *
 * @param page 0 = 状态页，1 = 诊断页，2 = 自动轮播（默认）
 */
void oled_set_page(uint8_t page);

/** 读当前页面选择（2 = 自动） */
uint8_t oled_get_page(void);

#ifdef __cplusplus
}
#endif

#endif /* __OLED_H__ */
