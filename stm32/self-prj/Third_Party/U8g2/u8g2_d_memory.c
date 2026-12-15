/* u8g2_d_memory.c */
/* generated code, codebuild, u8g2 project */

#include "u8g2.h"

/* 128x64 单色屏的整屏缓冲：128 * 64 / 8 = 1024 字节，共 8 页。
   函数名与 u8g2.h:476 的生成声明保持一致（u8g2_m_16_8_f = 16 瓦片 x 8 页）。 */
uint8_t *u8g2_m_16_8_f(uint8_t *page_cnt)
{
  static uint8_t buf[1024];
  *page_cnt = 8;
  return buf;
}

/* end of generated code */
