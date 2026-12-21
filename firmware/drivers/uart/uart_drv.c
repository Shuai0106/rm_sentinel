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

/* 普通日志的发送环形缓冲（大小必须是 2 的幂） */
#define UART_TX_BUF_SIZE    1024U
#define UART_TX_BUF_MASK    (UART_TX_BUF_SIZE - 1U)

static uint8_t  s_tx_buf[UART_TX_BUF_SIZE];
static uint16_t s_tx_head = 0U;
static uint16_t s_tx_tail = 0U;
static uint32_t s_tx_dropped = 0U;
static uint32_t s_rx_overrun = 0U;

void uart_debug_init(void)
{
    s_tx_head = 0U;
    s_tx_tail = 0U;
    s_tx_dropped = 0U;
    s_rx_overrun = 0U;
}

void uart_debug_poll(void)
{
    while (s_tx_tail != s_tx_head)
    {
        if ((USART1->SR & USART_SR_TXE) == 0U)
        {
            break;
        }
        USART1->DR = (uint16_t)s_tx_buf[s_tx_tail];
        s_tx_tail = (uint16_t)((s_tx_tail + 1U) & UART_TX_BUF_MASK);
    }
}

err_t uart_debug_write(const uint8_t *data, uint16_t len, uint32_t timeout_ms)
{
    uint16_t used;
    uint16_t room;
    uint16_t i;

    (void)timeout_ms;

    if ((data == NULL) || (len == 0U))
    {
        return ERR_PARAM;
    }
    if (len > (UART_TX_BUF_SIZE - 1U))
    {
        s_tx_dropped++;
        return ERR_RANGE;
    }

    used = (uint16_t)((s_tx_head - s_tx_tail) & UART_TX_BUF_MASK);
    room = (uint16_t)((UART_TX_BUF_SIZE - 1U) - used);

    if (len > room)
    {
        /* 整条丢弃，不让半条日志把后面的字节拼乱 */
        s_tx_dropped++;
        return ERR_NOMEM;
    }

    for (i = 0U; i < len; i++)
    {
        s_tx_buf[s_tx_head] = data[i];
        s_tx_head = (uint16_t)((s_tx_head + 1U) & UART_TX_BUF_MASK);
    }

    uart_debug_poll();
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

    return uart_debug_write((const uint8_t *)s, (uint16_t)len, 0U);
}

bool uart_debug_read_byte(uint8_t *out)
{
    uint32_t sr = USART1->SR;

    if ((sr & USART_SR_RXNE) != 0U)
    {
        uint8_t v = (uint8_t)(USART1->DR & 0xFFU);
        if (out != NULL)
        {
            *out = v;
        }
        return true;
    }

    if ((sr & USART_SR_ORE) != 0U)
    {
        /* 读 SR 后再读 DR 清溢出标志；字节已乱，丢弃 */
        (void)USART1->DR;
        s_rx_overrun++;
    }

    return false;
}

uint32_t uart_debug_tx_dropped(void)
{
    return s_tx_dropped;
}

uint32_t uart_debug_rx_overrun(void)
{
    return s_rx_overrun;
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
