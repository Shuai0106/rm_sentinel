/**
  ******************************************************************************
  * @file    uart_drv.h
  * @brief   串口驱动（调试口 USART1）
  *
  * @note    提供三条路径：
  *          1. 常规日志路径（uart_debug_write）：写入环形缓冲后立即返回，
  *             主循环里调用 uart_debug_poll() 搬运；不会阻塞控制周期。
  *          2. 命令接收路径（uart_debug_read_byte）：非阻塞轮询 RXNE。
  *          3. 故障路径：直接写寄存器，不依赖 HAL 状态 / DMA / RTOS，
  *             用于 HardFault 现场输出
  ******************************************************************************
  */
#ifndef DRIVERS_UART_UART_DRV_H
#define DRIVERS_UART_UART_DRV_H

#include <stdint.h>
#include <stdbool.h>
#include "err.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 清空 TX 环形缓冲和计数（MX_USART1_UART_Init 之后、第一条日志之前调用）
 */
void uart_debug_init(void);

/**
 * @brief 把环形缓冲里的数据尽量写进 USART1（非阻塞）；主循环每圈调用
 */
void uart_debug_poll(void);

/**
 * @brief 把数据放入发送环形缓冲（非阻塞）
 * @param data 数据
 * @param len  长度
 * @param timeout_ms 保留参数（当前不等待）
 * @return ERR_OK 已入队；ERR_NOMEM 缓冲放不下整条（整条丢弃，保持日志行完整）
 * @note  输出速度 115200 bps，主循环需要以足够高的频率调用 uart_debug_poll()。
 */
err_t uart_debug_write(const uint8_t *data, uint16_t len, uint32_t timeout_ms);

/**
 * @brief 向调试串口写一个字符串（非阻塞，入队）
 */
err_t uart_debug_puts(const char *s);

/**
 * @brief 非阻塞读取一个收到的字节
 * @return true 读到一个字节；false 当前没有数据（或发生溢出已清标志）
 */
bool uart_debug_read_byte(uint8_t *out);

/**
 * @brief TX 环形缓冲因空间不足整条丢弃的次数（诊断用）
 */
uint32_t uart_debug_tx_dropped(void);

/**
 * @brief RX 溢出次数（主循环太慢没及时读走）
 */
uint32_t uart_debug_rx_overrun(void);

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
