/**
  ******************************************************************************
  * @file    uart_drv.h
  * @brief   串口驱动（调试口 USART1）
  *
  * @note    提供两条路径：
  *          1. 常规路径：走 HAL，带超时，可用于普通日志
  *          2. 故障路径：直接写寄存器，不依赖 HAL 状态 / DMA / RTOS，
  *             用于 HardFault 现场输出
  ******************************************************************************
  */
#ifndef DRIVERS_UART_UART_DRV_H
#define DRIVERS_UART_UART_DRV_H

#include <stdint.h>
#include "err.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 向调试串口写数据（阻塞，带超时）
 * @param data 数据
 * @param len  长度
 * @param timeout_ms 超时
 */
err_t uart_debug_write(const uint8_t *data, uint16_t len, uint32_t timeout_ms);

/**
 * @brief 向调试串口写一个字符串（阻塞，带超时）
 */
err_t uart_debug_puts(const char *s);

/**
 * @brief 故障安全版：直接写 USART1 寄存器，不依赖 HAL / DMA / RTOS
 * @note  只能在系统崩溃或初始化极早期使用。若 USART1 尚未初始化，
 *        输出会丢失，但不会卡死（带有限自旋）。
 */
void uart_debug_putc_blocking(char c);

/**
 * @brief 故障安全版：写字符串
 */
void uart_debug_puts_blocking(const char *s);

#ifdef __cplusplus
}
#endif

#endif /* DRIVERS_UART_UART_DRV_H */
