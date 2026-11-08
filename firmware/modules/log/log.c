/**
  ******************************************************************************
  * @file    log.c
  * @brief   分级日志实现
  ******************************************************************************
  */
#include "log.h"

#include "uart_drv.h"

#include <stdarg.h>
#include <stdio.h>

static const char *level_name(uint8_t lvl)
{
    switch (lvl)
    {
        case LOG_LVL_ERROR: return "ERROR";
        case LOG_LVL_WARN:  return "WARN ";
        case LOG_LVL_INFO:  return "INFO ";
        case LOG_LVL_DEBUG: return "DEBUG";
        default:            return "?????";
    }
}

void log_init(void)
{
    /* 目前串口由 CubeMX 的 MX_USART1_UART_Init() 初始化，这里无需额外动作。
     * 引入 RTOS 后，环形缓冲会在这里初始化。 */
}

err_t log_printf(uint8_t lvl, const char *tag, const char *fmt, ...)
{
    char    body[LOG_LINE_MAX];
    char    line[LOG_LINE_MAX];
    va_list args;
    int     n;

    if (fmt == NULL)
    {
        return ERR_PARAM;
    }

    va_start(args, fmt);
    n = vsnprintf(body, sizeof(body), fmt, args);
    va_end(args);

    if (n < 0)
    {
        return ERR_PARAM;
    }

    /* 统一加上 \r\n，调用方不用自己带 */
    n = snprintf(line, sizeof(line), "[%s] %s: %s\r\n",
                 level_name(lvl), (tag != NULL) ? tag : "?", body);

    if (n <= 0)
    {
        return ERR_PARAM;
    }

    if ((size_t)n >= sizeof(line))
    {
        n = (int)sizeof(line) - 1;
    }

    return uart_debug_write((const uint8_t *)line, (uint16_t)n, 100U);
}
