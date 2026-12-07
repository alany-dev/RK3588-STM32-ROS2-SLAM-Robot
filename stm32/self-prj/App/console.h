#ifndef __CONSOLE_H__
#define __CONSOLE_H__

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/* ==========================================================================
 * 调试控制台（USART1，115200 8N1）
 *
 * 设计说明
 * --------
 * prj 用的是 SEGGER RTT（走 SWD，不占串口）。本板把 USART1 接到了 CH9102F
 * 转 USB，所以改用 USART1 做 printf 重定向 —— 少一个依赖，插上 USB 就能看。
 *
 * printf 链路：
 *   printf() → newlib _write() [syscalls.c, weak]
 *            → __io_putchar() [本文件提供强定义]
 *            → HAL_UART_Transmit(&huart1, ...)
 *
 * 中断安全
 * --------
 * console_write() 用阻塞式 HAL_UART_Transmit，可在任务上下文调用。
 * **不要在 ISR 里调用**（HAL_UART_Transmit 会等 TC 标志，在 ISR 里会卡住
 * 整个中断）。ISR 里要输出请用 console_write_isr()。
 * ========================================================================== */

/** 初始化：清空并启动 USART1 接收中断（用于命令行输入，可选） */
void console_init(void);

/** 阻塞发送一段数据，返回发送字节数 */
int console_write(const char *buf, uint32_t len);

/** 阻塞发送一个字符串 */
void console_puts(const char *s);

/** printf 风格输出（内部用 vsnprintf，缓冲 128 字节，超长会截断） */
void console_printf(const char *fmt, ...);

/** 轮询式读取一个字节，无数据返回 -1。用于实现简易命令行 */
int console_getchar(void);

#ifdef __cplusplus
}
#endif

#endif /* __CONSOLE_H__ */
