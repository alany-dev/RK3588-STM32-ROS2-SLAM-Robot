#include "console.h"
#include "usart.h"
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

/* printf 重定向：newlib 的 _write()（syscalls.c 里的 weak 实现）会逐字节调用
 * __io_putchar()。这里提供强定义覆盖它。
 *
 * 注意：syscalls.c 里声明的是
 *     extern int __io_putchar(int ch) __attribute__((weak));
 * 我们给出无 weak 属性的同名定义，链接器就会选我们这份。 */
int __io_putchar(int ch)
{
    uint8_t c = (uint8_t)ch;
    HAL_UART_Transmit(&huart1, &c, 1, HAL_MAX_DELAY);
    return ch;
}

int __io_getchar(void)
{
    uint8_t c;
    if (HAL_UART_Receive(&huart1, &c, 1, 0) == HAL_OK) {
        return (int)c;
    }
    return -1;
}

void console_init(void)
{
    /* USART1 已由 MX_USART1_UART_Init() 初始化，这里不做动作。
     *
     * 接收中断的启动放在 App/shell.c 的 shell_init() 里 —— 那里才有环形缓冲
     * 和任务句柄，先 arm 接收却没有消费方会丢字节。 */
}

int console_write(const char *buf, uint32_t len)
{
    if (buf == NULL || len == 0u) {
        return 0;
    }
    if (HAL_UART_Transmit(&huart1, (uint8_t *)buf, (uint16_t)len, HAL_MAX_DELAY) != HAL_OK) {
        return -1;
    }
    return (int)len;
}

void console_puts(const char *s)
{
    if (s != NULL) {
        (void)console_write(s, (uint32_t)strlen(s));
    }
}

void console_printf(const char *fmt, ...)
{
    char buf[128];
    va_list ap;
    int n;

    va_start(ap, fmt);
    n = vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);

    if (n < 0) {
        return;
    }
    /* vsnprintf 返回"本该写入的长度"，可能大于缓冲；截断时只发 sizeof-1 */
    if (n >= (int)sizeof(buf)) {
        n = (int)sizeof(buf) - 1;
    }
    (void)console_write(buf, (uint32_t)n);
}

int console_getchar(void)
{
    uint8_t c;
    if (HAL_UART_Receive(&huart1, &c, 1, 0) == HAL_OK) {
        return (int)c;
    }
    return -1;
}
