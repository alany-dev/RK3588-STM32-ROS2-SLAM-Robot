#ifndef __OLED_H__
#define __OLED_H__

#ifdef __cplusplus
extern "C" {
#endif

// SSD1306 128x64，4 线 SPI（SCK PB13 / MOSI PC3 / CS PD12 / DC PD13 / RES PD14）
// 使用 Third_Party/U8g2，初始化后由 vRTTTelemetryTask 每 500ms 刷新。
void oled_init(void);
void oled_update(void);

#ifdef __cplusplus
}
#endif

#endif /* __OLED_H__ */
