/**
  ******************************************************************************
  * @file    uart_drv.c
  * @brief   串口驱动（调试口 USART1）
  ******************************************************************************
  */
#include "uart_drv.h"

#include "usart.h"

#include <string.h>

/* 故障路径的自旋上限：防止 USART 未初始化时死等 TXE */
#define UART_SPIN_LIMIT     200000U

err_t uart_debug_write(const uint8_t *data, uint16_t len, uint32_t timeout_ms)
{
    if ((data == NULL) || (len == 0U))
    {
        return ERR_PARAM;
    }

    if (HAL_UART_Transmit(&huart1, (uint8_t *)data, len, timeout_ms) != HAL_OK)
    {
        return ERR_TIMEOUT;
    }

    return ERR_OK;
}

err_t uart_debug_puts(const char *s)
{
    size_t len;

    if (s == NULL)
    {
        return ERR_PARAM;
    }

    len = strlen(s);
    if (len == 0U)
    {
        return ERR_OK;
    }
    if (len > 0xFFFFU)
    {
        len = 0xFFFFU;
    }

    return uart_debug_write((const uint8_t *)s, (uint16_t)len, 100U);
}

void uart_debug_putc_blocking(char c)
{
    uint32_t spin = 0U;

    /* 只等 TXE（发送寄存器空），不等 TC，避免故障时死等 */
    while (((USART1->SR & USART_SR_TXE) == 0U) && (spin < UART_SPIN_LIMIT))
    {
        spin++;
    }

    if (spin < UART_SPIN_LIMIT)
    {
        USART1->DR = (uint16_t)(uint8_t)c;
    }
}

void uart_debug_puts_blocking(const char *s)
{
    if (s == NULL)
    {
        return;
    }

    while (*s != '\0')
    {
        uart_debug_putc_blocking(*s);
        s++;
    }
}
