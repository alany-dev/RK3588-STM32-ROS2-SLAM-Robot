/* ==========================================================================
 * SSD1306 128x64 单色 OLED 驱动（4 线 SPI，写-only）+ 两页状态渲染
 *
 * 分层
 * ----
 *   1. 传输层   oled_cmd() / oled_data()      —— CS/DC 手动控制，数据走 hspi2
 *   2. 帧缓冲   1KB，页式布局 buf[page*128 + x]，bit0 是页内最上一行
 *   3. 绘图     像素/线/框/字符串/printf，全部写帧缓冲，不碰总线
 *   4. 渲染     状态页 + 诊断页，从各模块的 getter 取数据
 *   5. 任务     5Hz，200ms 一次，osPriorityLow
 *
 * 为什么刷新是"整屏推送"而不是脏页
 * --------------------------------
 *   整屏 1024B @ 5.25MHz ≈ 1.6ms，5Hz 下 CPU 占用 0.8%。做脏页跟踪要额外
 *   维护位图并处理跨页字符，收益为零，复杂度不小 —— 不做。
 *
 * 为什么不用 %f
 * -------------
 *   工程虽已加 `-u _printf_float`（否则 %f 静默输出空），但 vsnprintf 的
 *   浮点分支额外吃约 300B 栈。本任务栈 1024B，还要放 64B 格式化缓冲，
 *   所以一律用整数拼：先 ×10 取整，再用 fmt_tenths() 插小数点。
 * ========================================================================== */

#include "oled.h"

#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include "main.h"
#include "spi.h"
#include "can.h"

#include "ackermann.h"
#include "app_tasks.h"
#include "battery.h"
#include "can_protocol.h"
#include "gimbal.h"
#include "imu.h"
#include "motor.h"

#include "cmsis_os.h"

/* --------------------------------------------------------------------------
 * SSD1306 命令字
 * -------------------------------------------------------------------------- */
#define SSD_CMD_DISPLAYOFF          0xAE
#define SSD_CMD_DISPLAYON           0xAF
#define SSD_CMD_SETCONTRAST         0x81
#define SSD_CMD_DISPLAYALLON_RESUME 0xA4
#define SSD_CMD_NORMALDISPLAY       0xA6
#define SSD_CMD_INVERTDISPLAY       0xA7
#define SSD_CMD_SETMULTIPLEX        0xA8
#define SSD_CMD_SETDISPLAYOFFSET    0xD3
#define SSD_CMD_SETCOMPINS          0xDA
#define SSD_CMD_SETDISPLAYCLOCKDIV  0xD5
#define SSD_CMD_SETPRECHARGE        0xD9
#define SSD_CMD_SETVCOMDETECT       0xDB
#define SSD_CMD_CHARGEPUMP          0x8D
#define SSD_CMD_MEMORYMODE          0x20
#define SSD_CMD_COLUMNADDR          0x21
#define SSD_CMD_PAGEADDR            0x22
#define SSD_CMD_SEGREMAP            0xA0
#define SSD_CMD_COMSCANDEC          0xC8
#define SSD_CMD_SETSTARTLINE        0x40

#define SSD_MEM_HORIZONTAL          0x00

/* --------------------------------------------------------------------------
 * 5x7 点阵字库：ASCII 0x20..0x7E 共 95 字，每字 5 列
 * 每字节一列，bit0 = 最上一行，bit6 = 第 7 行；第 6 列留空做字间距
 * -------------------------------------------------------------------------- */
static const uint8_t s_font5x7[95][5] = {
    {0x00, 0x00, 0x00, 0x00, 0x00}, /* 0x20 ' '  */
    {0x00, 0x00, 0x5F, 0x00, 0x00}, /* 0x21 '!'  */
    {0x00, 0x07, 0x00, 0x07, 0x00}, /* 0x22 '"'  */
    {0x14, 0x7F, 0x14, 0x7F, 0x14}, /* 0x23 '#'  */
    {0x24, 0x2A, 0x7F, 0x2A, 0x12}, /* 0x24 '$'  */
    {0x23, 0x13, 0x08, 0x64, 0x62}, /* 0x25 '%'  */
    {0x36, 0x49, 0x55, 0x22, 0x50}, /* 0x26 '&'  */
    {0x00, 0x05, 0x03, 0x00, 0x00}, /* 0x27 '\'' */
    {0x00, 0x1C, 0x22, 0x41, 0x00}, /* 0x28 '('  */
    {0x00, 0x41, 0x22, 0x1C, 0x00}, /* 0x29 ')'  */
    {0x14, 0x08, 0x3E, 0x08, 0x14}, /* 0x2A '*'  */
    {0x08, 0x08, 0x3E, 0x08, 0x08}, /* 0x2B '+'  */
    {0x00, 0x50, 0x30, 0x00, 0x00}, /* 0x2C ','  */
    {0x08, 0x08, 0x08, 0x08, 0x08}, /* 0x2D '-'  */
    {0x00, 0x60, 0x60, 0x00, 0x00}, /* 0x2E '.'  */
    {0x20, 0x10, 0x08, 0x04, 0x02}, /* 0x2F '/'  */
    {0x3E, 0x51, 0x49, 0x45, 0x3E}, /* 0x30 '0'  */
    {0x00, 0x42, 0x7F, 0x40, 0x00}, /* 0x31 '1'  */
    {0x42, 0x61, 0x51, 0x49, 0x46}, /* 0x32 '2'  */
    {0x21, 0x41, 0x45, 0x4B, 0x31}, /* 0x33 '3'  */
    {0x18, 0x14, 0x12, 0x7F, 0x10}, /* 0x34 '4'  */
    {0x27, 0x45, 0x45, 0x45, 0x39}, /* 0x35 '5'  */
    {0x3C, 0x4A, 0x49, 0x49, 0x30}, /* 0x36 '6'  */
    {0x01, 0x71, 0x09, 0x05, 0x03}, /* 0x37 '7'  */
    {0x36, 0x49, 0x49, 0x49, 0x36}, /* 0x38 '8'  */
    {0x06, 0x49, 0x49, 0x29, 0x1E}, /* 0x39 '9'  */
    {0x00, 0x36, 0x36, 0x00, 0x00}, /* 0x3A ':'  */
    {0x00, 0x56, 0x36, 0x00, 0x00}, /* 0x3B ';'  */
    {0x08, 0x14, 0x22, 0x41, 0x00}, /* 0x3C '<'  */
    {0x14, 0x14, 0x14, 0x14, 0x14}, /* 0x3D '='  */
    {0x00, 0x41, 0x22, 0x14, 0x08}, /* 0x3E '>'  */
    {0x02, 0x01, 0x51, 0x09, 0x06}, /* 0x3F '?'  */
    {0x32, 0x49, 0x79, 0x41, 0x3E}, /* 0x40 '@'  */
    {0x7E, 0x11, 0x11, 0x11, 0x7E}, /* 0x41 'A'  */
    {0x7F, 0x49, 0x49, 0x49, 0x36}, /* 0x42 'B'  */
    {0x3E, 0x41, 0x41, 0x41, 0x22}, /* 0x43 'C'  */
    {0x7F, 0x41, 0x41, 0x22, 0x1C}, /* 0x44 'D'  */
    {0x7F, 0x49, 0x49, 0x49, 0x41}, /* 0x45 'E'  */
    {0x7F, 0x09, 0x09, 0x09, 0x01}, /* 0x46 'F'  */
    {0x3E, 0x41, 0x49, 0x49, 0x7A}, /* 0x47 'G'  */
    {0x7F, 0x08, 0x08, 0x08, 0x7F}, /* 0x48 'H'  */
    {0x00, 0x41, 0x7F, 0x41, 0x00}, /* 0x49 'I'  */
    {0x20, 0x40, 0x41, 0x3F, 0x01}, /* 0x4A 'J'  */
    {0x7F, 0x08, 0x14, 0x22, 0x41}, /* 0x4B 'K'  */
    {0x7F, 0x40, 0x40, 0x40, 0x40}, /* 0x4C 'L'  */
    {0x7F, 0x02, 0x0C, 0x02, 0x7F}, /* 0x4D 'M'  */
    {0x7F, 0x04, 0x08, 0x10, 0x7F}, /* 0x4E 'N'  */
    {0x3E, 0x41, 0x41, 0x41, 0x3E}, /* 0x4F 'O'  */
    {0x7F, 0x09, 0x09, 0x09, 0x06}, /* 0x50 'P'  */
    {0x3E, 0x41, 0x51, 0x21, 0x5E}, /* 0x51 'Q'  */
    {0x7F, 0x09, 0x19, 0x29, 0x46}, /* 0x52 'R'  */
    {0x46, 0x49, 0x49, 0x49, 0x31}, /* 0x53 'S'  */
    {0x01, 0x01, 0x7F, 0x01, 0x01}, /* 0x54 'T'  */
    {0x3F, 0x40, 0x40, 0x40, 0x3F}, /* 0x55 'U'  */
    {0x1F, 0x20, 0x40, 0x20, 0x1F}, /* 0x56 'V'  */
    {0x3F, 0x40, 0x38, 0x40, 0x3F}, /* 0x57 'W'  */
    {0x63, 0x14, 0x08, 0x14, 0x63}, /* 0x58 'X'  */
    {0x07, 0x08, 0x70, 0x08, 0x07}, /* 0x59 'Y'  */
    {0x61, 0x51, 0x49, 0x45, 0x43}, /* 0x5A 'Z'  */
    {0x00, 0x7F, 0x41, 0x41, 0x00}, /* 0x5B '['  */
    {0x02, 0x04, 0x08, 0x10, 0x20}, /* 0x5C '\\' */
    {0x00, 0x41, 0x41, 0x7F, 0x00}, /* 0x5D ']'  */
    {0x04, 0x02, 0x01, 0x02, 0x04}, /* 0x5E '^'  */
    {0x40, 0x40, 0x40, 0x40, 0x40}, /* 0x5F '_'  */
    {0x00, 0x01, 0x02, 0x04, 0x00}, /* 0x60 '`'  */
    {0x20, 0x54, 0x54, 0x54, 0x78}, /* 0x61 'a'  */
    {0x7F, 0x48, 0x44, 0x44, 0x38}, /* 0x62 'b'  */
    {0x38, 0x44, 0x44, 0x44, 0x20}, /* 0x63 'c'  */
    {0x38, 0x44, 0x44, 0x48, 0x7F}, /* 0x64 'd'  */
    {0x38, 0x54, 0x54, 0x54, 0x18}, /* 0x65 'e'  */
    {0x08, 0x7E, 0x09, 0x01, 0x02}, /* 0x66 'f'  */
    {0x0C, 0x52, 0x52, 0x52, 0x3E}, /* 0x67 'g'  */
    {0x7F, 0x08, 0x04, 0x04, 0x78}, /* 0x68 'h'  */
    {0x00, 0x44, 0x7D, 0x40, 0x00}, /* 0x69 'i'  */
    {0x20, 0x40, 0x44, 0x3D, 0x00}, /* 0x6A 'j'  */
    {0x7F, 0x10, 0x28, 0x44, 0x00}, /* 0x6B 'k'  */
    {0x00, 0x41, 0x7F, 0x40, 0x00}, /* 0x6C 'l'  */
    {0x7C, 0x04, 0x18, 0x04, 0x78}, /* 0x6D 'm'  */
    {0x7C, 0x08, 0x04, 0x04, 0x78}, /* 0x6E 'n'  */
    {0x38, 0x44, 0x44, 0x44, 0x38}, /* 0x6F 'o'  */
    {0x7C, 0x14, 0x14, 0x14, 0x08}, /* 0x70 'p'  */
    {0x08, 0x14, 0x14, 0x18, 0x7C}, /* 0x71 'q'  */
    {0x7C, 0x08, 0x04, 0x04, 0x08}, /* 0x72 'r'  */
    {0x48, 0x54, 0x54, 0x54, 0x20}, /* 0x73 's'  */
    {0x04, 0x3F, 0x44, 0x40, 0x20}, /* 0x74 't'  */
    {0x3C, 0x40, 0x40, 0x20, 0x7C}, /* 0x75 'u'  */
    {0x1C, 0x20, 0x40, 0x20, 0x1C}, /* 0x76 'v'  */
    {0x3C, 0x40, 0x30, 0x40, 0x3C}, /* 0x77 'w'  */
    {0x44, 0x28, 0x10, 0x28, 0x44}, /* 0x78 'x'  */
    {0x0C, 0x50, 0x50, 0x50, 0x3C}, /* 0x79 'y'  */
    {0x44, 0x64, 0x54, 0x4C, 0x44}, /* 0x7A 'z'  */
    {0x00, 0x08, 0x36, 0x41, 0x00}, /* 0x7B '{'  */
    {0x00, 0x00, 0x7F, 0x00, 0x00}, /* 0x7C '|'  */
    {0x00, 0x41, 0x36, 0x08, 0x00}, /* 0x7D '}'  */
    {0x08, 0x08, 0x2A, 0x1C, 0x08}, /* 0x7E '~'  */
};

/* --------------------------------------------------------------------------
 * 模块状态
 * -------------------------------------------------------------------------- */
static uint8_t s_buf[OLED_BUF_SIZE];    /* 页式帧缓冲：buf[page*128 + x] */

static uint8_t s_page_sel = 2u;         /* 0 = 状态页，1 = 诊断页，2 = 自动 */
static uint8_t s_auto_page = 0u;        /* 自动模式下当前显示的页 */
static uint8_t s_auto_div = 0u;         /* 自动切换分频计数 */

static osThreadId_t s_oled_task = NULL;

#define OLED_REFRESH_MS     200u        /* 5Hz */
#define OLED_AUTO_SWAP_CYC  20u         /* 20 × 200ms = 4s 换页 */

/* ==========================================================================
 * 传输层
 * ========================================================================== */

static void oled_cmd(uint8_t c)
{
    HAL_GPIO_WritePin(LCD_DC_GPIO_Port, LCD_DC_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(LCD_CS_GPIO_Port, LCD_CS_Pin, GPIO_PIN_RESET);
    (void)HAL_SPI_Transmit(&hspi2, &c, 1u, 10u);
    HAL_GPIO_WritePin(LCD_CS_GPIO_Port, LCD_CS_Pin, GPIO_PIN_SET);
}

static void oled_data(const uint8_t *d, uint16_t n)
{
    HAL_GPIO_WritePin(LCD_DC_GPIO_Port, LCD_DC_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(LCD_CS_GPIO_Port, LCD_CS_Pin, GPIO_PIN_RESET);
    (void)HAL_SPI_Transmit(&hspi2, d, n, 100u);
    HAL_GPIO_WritePin(LCD_CS_GPIO_Port, LCD_CS_Pin, GPIO_PIN_SET);
}

/* ==========================================================================
 * 初始化
 * ========================================================================== */

void oled_init(void)
{
    uint8_t seq[32];
    uint8_t n = 0u;

    /* 复位：RES 低 ≥3µs，这里给 10ms；松开后等 120ms 让内部振荡器稳定 */
    HAL_GPIO_WritePin(LCD_CS_GPIO_Port, LCD_CS_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(LCD_DC_GPIO_Port, LCD_DC_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(LCD_RES_GPIO_Port, LCD_RES_Pin, GPIO_PIN_RESET);
    HAL_Delay(10);
    HAL_GPIO_WritePin(LCD_RES_GPIO_Port, LCD_RES_Pin, GPIO_PIN_SET);
    HAL_Delay(120);

    /* 初始化序列（照 Adafruit SSD1306 的标准流程） */
    oled_cmd(SSD_CMD_DISPLAYOFF);

    seq[n++] = SSD_CMD_SETDISPLAYCLOCKDIV; seq[n++] = 0x80;   /* 默认分频/振荡频率 */
    seq[n++] = SSD_CMD_SETMULTIPLEX;       seq[n++] = (uint8_t)(OLED_HEIGHT - 1);
    seq[n++] = SSD_CMD_SETDISPLAYOFFSET;   seq[n++] = 0x00;
    seq[n++] = (uint8_t)(SSD_CMD_SETSTARTLINE | 0x00);
    seq[n++] = SSD_CMD_CHARGEPUMP;         seq[n++] = 0x14;   /* 内部电荷泵 7.5V */
    seq[n++] = SSD_CMD_MEMORYMODE;         seq[n++] = SSD_MEM_HORIZONTAL;
    seq[n++] = (uint8_t)(SSD_CMD_SEGREMAP | 0x01);            /* 左右不镜像 */
    seq[n++] = SSD_CMD_COMSCANDEC;                            /* 上下不镜像 */
    seq[n++] = SSD_CMD_SETCOMPINS;
    seq[n++] = (OLED_HEIGHT == 64) ? 0x12 : 0x02;             /* 64 行交替 / 32 行顺序 */
    seq[n++] = SSD_CMD_SETCONTRAST;        seq[n++] = 0xCF;
    seq[n++] = SSD_CMD_SETPRECHARGE;       seq[n++] = 0xF1;
    seq[n++] = SSD_CMD_SETVCOMDETECT;      seq[n++] = 0x30;
    seq[n++] = SSD_CMD_DISPLAYALLON_RESUME;
    seq[n++] = SSD_CMD_NORMALDISPLAY;
    seq[n++] = SSD_CMD_DISPLAYON;

    for (uint8_t i = 0u; i < n; i++) {
        oled_cmd(seq[i]);
    }

    /* 背光开（高有效） */
    HAL_GPIO_WritePin(LCD_BLK_GPIO_Port, LCD_BLK_Pin, GPIO_PIN_SET);

    oled_clear();
    oled_refresh();

    /* 开机画面：让"屏是不是活的"这件事一眼可判 */
    oled_draw_str(0, 16, "TARS MCU v1.2", 1);
    oled_draw_str(0, 32, "SSD1306 128x64", 1);
    oled_draw_str(0, 48, "booting...", 1);
    oled_refresh();

    s_page_sel  = 2u;
    s_auto_page = 0u;
    s_auto_div  = 0u;
}

/* ==========================================================================
 * 绘图原语（只写帧缓冲）
 * ========================================================================== */

void oled_clear(void)
{
    (void)memset(s_buf, 0x00, sizeof(s_buf));
}

void oled_refresh(void)
{
    /* 水平寻址：列 0..127、页 0..PAGES-1，随后连续写 OLED_BUF_SIZE 字节 */
    oled_cmd(SSD_CMD_COLUMNADDR);
    oled_cmd(0x00);
    oled_cmd((uint8_t)(OLED_WIDTH - 1));
    oled_cmd(SSD_CMD_PAGEADDR);
    oled_cmd(0x00);
    oled_cmd((uint8_t)(OLED_PAGES - 1));
    oled_data(s_buf, (uint16_t)OLED_BUF_SIZE);
}

void oled_draw_pixel(int16_t x, int16_t y, uint8_t on)
{
    if (x < 0 || x >= OLED_WIDTH || y < 0 || y >= OLED_HEIGHT) {
        return;
    }
    if (on) {
        s_buf[((uint16_t)y >> 3) * OLED_WIDTH + (uint16_t)x] |= (uint8_t)(1u << (y & 7));
    } else {
        s_buf[((uint16_t)y >> 3) * OLED_WIDTH + (uint16_t)x] &= (uint8_t)~(1u << (y & 7));
    }
}

void oled_draw_hline(int16_t x, int16_t y, int16_t w, uint8_t on)
{
    for (int16_t i = 0; i < w; i++) {
        oled_draw_pixel((int16_t)(x + i), y, on);
    }
}

void oled_draw_vline(int16_t x, int16_t y, int16_t h, uint8_t on)
{
    for (int16_t i = 0; i < h; i++) {
        oled_draw_pixel(x, (int16_t)(y + i), on);
    }
}

void oled_draw_frame(int16_t x, int16_t y, int16_t w, int16_t h, uint8_t on)
{
    oled_draw_hline(x, y, w, on);
    oled_draw_hline(x, (int16_t)(y + h - 1), w, on);
    oled_draw_vline(x, y, h, on);
    oled_draw_vline((int16_t)(x + w - 1), y, h, on);
}

void oled_draw_rect(int16_t x, int16_t y, int16_t w, int16_t h, uint8_t on)
{
    for (int16_t j = 0; j < h; j++) {
        oled_draw_hline(x, (int16_t)(y + j), w, on);
    }
}

int16_t oled_draw_str(int16_t x, int16_t y, const char *s, uint8_t scale)
{
    if (s == NULL) {
        return x;
    }
    if (scale == 0u) {
        scale = 1u;
    }

    while (*s != '\0') {
        uint8_t c = (uint8_t)*s++;
        if (c < 0x20u || c > 0x7Eu) {
            c = (uint8_t)'?';
        }
        const uint8_t *g = s_font5x7[c - 0x20u];

        for (uint8_t col = 0u; col < 5u; col++) {
            uint8_t bits = g[col];
            for (uint8_t row = 0u; row < 7u; row++) {
                if ((bits & (uint8_t)(1u << row)) == 0u) {
                    continue;
                }
                if (scale == 1u) {
                    oled_draw_pixel((int16_t)(x + col), (int16_t)(y + row), 1u);
                } else {
                    /* 放大：画 scale×scale 的实心方块 */
                    for (uint8_t dy = 0u; dy < scale; dy++) {
                        for (uint8_t dx = 0u; dx < scale; dx++) {
                            oled_draw_pixel((int16_t)(x + col * scale + dx),
                                            (int16_t)(y + row * scale + dy), 1u);
                        }
                    }
                }
            }
        }
        x = (int16_t)(x + OLED_FONT_W * scale);
    }

    return x;
}

int16_t oled_printf(int16_t x, int16_t y, uint8_t scale, const char *fmt, ...)
{
    char buf[64];
    va_list ap;

    va_start(ap, fmt);
    (void)vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);

    return oled_draw_str(x, y, buf, scale);
}

void oled_set_contrast(uint8_t contrast)
{
    oled_cmd(SSD_CMD_SETCONTRAST);
    oled_cmd(contrast);
}

void oled_set_power(uint8_t on)
{
    oled_cmd(on ? SSD_CMD_DISPLAYON : SSD_CMD_DISPLAYOFF);
    HAL_GPIO_WritePin(LCD_BLK_GPIO_Port, LCD_BLK_Pin,
                      on ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

void oled_set_page(uint8_t page)
{
    s_page_sel  = (page > 2u) ? 2u : page;
    s_auto_div  = 0u;
    s_auto_page = 0u;
}

uint8_t oled_get_page(void)
{
    return s_page_sel;
}

/* ==========================================================================
 * 数字格式化辅助（不用 %f）
 * ========================================================================== */

/** 把 0.1 单位的整数写成 "[+-]D.D"；always_sign 时正数也带 '+' */
static void fmt_tenths(char *dst, size_t n, int32_t v10, uint8_t always_sign)
{
    int32_t a = (v10 < 0) ? -v10 : v10;
    const char *sign = (v10 < 0) ? "-" : (always_sign ? "+" : "");

    (void)snprintf(dst, n, "%s%ld.%ld", sign, (long)(a / 10), (long)(a % 10));
}

/** 把 0.01 单位的整数写成 "[+-]D.DD" */
static void fmt_hundredths(char *dst, size_t n, int32_t v100, uint8_t always_sign)
{
    int32_t a = (v100 < 0) ? -v100 : v100;
    const char *sign = (v100 < 0) ? "-" : (always_sign ? "+" : "");

    (void)snprintf(dst, n, "%s%ld.%02ld", sign, (long)(a / 100), (long)(a % 100));
}

/** 秒 → "H:MM:SS" */
static void fmt_uptime(char *dst, size_t n, uint32_t sec)
{
    (void)snprintf(dst, n, "%lu:%02lu:%02lu",
                   (unsigned long)(sec / 3600u),
                   (unsigned long)((sec / 60u) % 60u),
                   (unsigned long)(sec % 60u));
}

/* ==========================================================================
 * 第 0 页：运行状态
 *
 *   TARS MCU      EN1
 *   BAT 12.4V OK
 *   v  150 w +0.51
 *   L  120 R  180
 *   STR +12.3deg
 *   PAN +10 TILT-05
 *   IMU r+01 p-02
 *   CAN OK
 * ========================================================================== */

static void render_status_page(void)
{
    /* b 要容得下最长的拼接："PAN" + 11 + " TIL" + 11 = 29，
     * 取 40 留余量 —— 24 会触发 -Wformat-truncation。 */
    char b[40];
    char t1[12];
    char t2[12];

    const Ackermann *ak = ackermann_get();
    const Gimbal    *gb = gimbal_get();
    const Battery   *bt = battery_get();
    const Motor     *ml = motor_get(MOTOR_M2_LB);
    const Motor     *mr = motor_get(MOTOR_M1_RB);

    /* --- 第 0 行：标题 + 动力使能 --- */
    oled_draw_str(0, 0, "TARS MCU", 1);
    (void)snprintf(b, sizeof(b), "EN%u", (unsigned)(ak != NULL ? ak->enabled : 0u));
    oled_draw_str((int16_t)(OLED_WIDTH - 3 * OLED_FONT_W), 0, b, 1);

    /* --- 第 1 行：电池 --- */
    if (bt != NULL && bt->valid) {
        (void)snprintf(b, sizeof(b), "BAT %lu.%luV %s",
                       (unsigned long)(bt->vbat_mv / 1000u),
                       (unsigned long)((bt->vbat_mv % 1000u) / 100u),
                       battery_is_low() ? "LOW" : "OK");
    } else {
        (void)snprintf(b, sizeof(b), "BAT --.-V --");
    }
    oled_draw_str(0, 8, b, 1);

    /* --- 第 2 行：线速度 / 角速度 --- */
    if (ak != NULL) {
        fmt_hundredths(t1, sizeof(t1), (int32_t)(ak->omega_rads * 100.0f), 1u);
        (void)snprintf(b, sizeof(b), "v%5d w%s", (int)ak->v_mms, t1);
    } else {
        (void)snprintf(b, sizeof(b), "v    - w  -");
    }
    oled_draw_str(0, 16, b, 1);

    /* --- 第 3 行：左右轮实测转速 --- */
    (void)snprintf(b, sizeof(b), "L%5d R%5d",
                   (ml != NULL) ? (int)ml->actual_speed : 0,
                   (mr != NULL) ? (int)mr->actual_speed : 0);
    oled_draw_str(0, 24, b, 1);

    /* --- 第 4 行：转向角 --- */
    if (ak != NULL) {
        fmt_tenths(t1, sizeof(t1), (int32_t)(ak->steer_rad * 572.9578f), 1u);
        (void)snprintf(b, sizeof(b), "STR %sdeg", t1);
    } else {
        (void)snprintf(b, sizeof(b), "STR --.-deg");
    }
    oled_draw_str(0, 32, b, 1);

    /* --- 第 5 行：云台 pan / tilt --- */
    if (gb != NULL) {
        fmt_tenths(t1, sizeof(t1), (int32_t)(gb->pan_deg * 10.0f), 1u);
        fmt_tenths(t2, sizeof(t2), (int32_t)(gb->tilt_deg * 10.0f), 1u);
        (void)snprintf(b, sizeof(b), "PAN%s TIL%s", t1, t2);
    } else {
        (void)snprintf(b, sizeof(b), "PAN -- TIL --");
    }
    oled_draw_str(0, 40, b, 1);

    /* --- 第 6 行：姿态（roll / pitch） --- */
    fmt_tenths(t1, sizeof(t1), (int32_t)(g_attitude.roll * 10.0f), 1u);
    fmt_tenths(t2, sizeof(t2), (int32_t)(g_attitude.pitch * 10.0f), 1u);
    (void)snprintf(b, sizeof(b), "IMU r%s p%s", t1, t2);
    oled_draw_str(0, 48, b, 1);

    /* --- 第 7 行：CAN 状态 --- */
    if (can_estop_active()) {
        (void)snprintf(b, sizeof(b), "CAN ESTOP");
    } else if ((can_get_status_flags() & SYS_FLAG_FAULT) != 0u) {
        (void)snprintf(b, sizeof(b), "CAN ERR %u", (unsigned)can_get_fault_code());
    } else {
        (void)snprintf(b, sizeof(b), "CAN OK");
    }
    oled_draw_str(0, 56, b, 1);
}

/* ==========================================================================
 * 第 1 页：诊断
 *
 *   DIAG  up 0:12:34
 *   CAN esr 00000000
 *   flg 00 flt 000
 *   GYRO -12 8 3
 *   ACC 120 -30 4090
 *   TMP 31.2 IMU1
 *   STK 512 640 700
 *   PWR EN1 IMU1
 * ========================================================================== */

static void render_diag_page(void)
{
    char b[24];
    char t1[12];

    /* --- 第 0 行：标题 + 运行时长 --- */
    oled_draw_str(0, 0, "DIAG", 1);
    fmt_uptime(t1, sizeof(t1), (uint32_t)(xTaskGetTickCount() / configTICK_RATE_HZ));
    (void)snprintf(b, sizeof(b), "up %s", t1);
    oled_draw_str((int16_t)(OLED_WIDTH - (int16_t)strlen(b) * OLED_FONT_W), 0, b, 1);

    /* --- 第 1 行：CAN 错误状态寄存器（TEC/REC/BOFF/EPV/EWGF 全在里面） --- */
    (void)snprintf(b, sizeof(b), "CAN esr %08lX",
                   (unsigned long)hcan1.Instance->ESR);
    oled_draw_str(0, 8, b, 1);

    /* --- 第 2 行：系统标志 + 故障码 --- */
    (void)snprintf(b, sizeof(b), "flg %02X flt %03u",
                   (unsigned)can_get_status_flags(),
                   (unsigned)can_get_fault_code());
    oled_draw_str(0, 16, b, 1);

    /* --- 第 3/4/5 行：IMU 原始值（轴向核对时最有用） --- */
    (void)snprintf(b, sizeof(b), "GYRO %5d%5d%5d",
                   (int)g_imu_data.gyro[0], (int)g_imu_data.gyro[1], (int)g_imu_data.gyro[2]);
    oled_draw_str(0, 24, b, 1);

    (void)snprintf(b, sizeof(b), "ACC %5d%5d%5d",
                   (int)g_imu_data.accel[0], (int)g_imu_data.accel[1], (int)g_imu_data.accel[2]);
    oled_draw_str(0, 32, b, 1);

    /* QMI8658 温度：raw/256 + 25，单位 °C，取 0.1 精度 */
    fmt_tenths(t1, sizeof(t1), (int32_t)(((int32_t)g_imu_data.temp * 1000L / 256L) + 25000L) / 100L, 0u);
    (void)snprintf(b, sizeof(b), "TMP %s IMU%u", t1, (unsigned)(g_imu_ready ? 1u : 0u));
    oled_draw_str(0, 40, b, 1);

    /* --- 第 6 行：三个任务的历史最小剩余栈（调栈用） --- */
    (void)snprintf(b, sizeof(b), "STK %3u%4u%4u",
                   (unsigned)uxTaskGetStackHighWaterMark(g_motor_task_handle),
                   (unsigned)uxTaskGetStackHighWaterMark(g_imu_task_handle),
                   (unsigned)uxTaskGetStackHighWaterMark(g_cmd_task_handle));
    oled_draw_str(0, 48, b, 1);

    /* --- 第 7 行：动力开关 / IMU / 电池有效性 --- */
    (void)snprintf(b, sizeof(b), "PWR EN%u IMU%u BAT%u",
                   (unsigned)(motor_power_enabled() ? 1u : 0u),
                   (unsigned)(g_imu_ready ? 1u : 0u),
                   (unsigned)((battery_get() != NULL && battery_get()->valid) ? 1u : 0u));
    oled_draw_str(0, 56, b, 1);
}

/* ==========================================================================
 * 任务
 * ========================================================================== */

static void oled_task(void *argument)
{
    (void)argument;

    for (;;) {
        /* 决定这一帧画哪一页 */
        uint8_t page;

        if (s_page_sel < 2u) {
            page = s_page_sel;
        } else {
            if (++s_auto_div >= OLED_AUTO_SWAP_CYC) {
                s_auto_div  = 0u;
                s_auto_page = (uint8_t)((s_auto_page + 1u) & 0x01u);
            }
            page = s_auto_page;
        }

        oled_clear();
        if (page == 0u) {
            render_status_page();
        } else {
            render_diag_page();
        }

        /* 左上角一个 3x3 心跳点，肉眼可判"任务还在跑" */
        oled_draw_rect((int16_t)(OLED_WIDTH - 4), 0, 3, 3, 1u);

        oled_refresh();

        osDelay(OLED_REFRESH_MS);
    }
}

void oled_task_start(void)
{
    const osThreadAttr_t attr = {
        .name       = "oled",
        .stack_size = 1024u,
        .priority   = osPriorityLow,
    };

    if (s_oled_task == NULL) {
        s_oled_task = osThreadNew(oled_task, NULL, &attr);
    }
}
