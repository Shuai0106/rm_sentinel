/**
  ******************************************************************************
  * @file    board.h
  * @brief   板级初始化与底层计时
  ******************************************************************************
  */
#ifndef BSP_BOARD_H
#define BSP_BOARD_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 板级初始化（时钟已在 CubeMX 侧配好，这里只开 CPU 级外设）
 * @note  必须在 HAL_Init() 之后、任何依赖 DWT 的代码之前调用
 */
void board_init(void);

/**
 * @brief 读取 DWT 周期计数器（CPU 周期，168 MHz 下 1 周期 ≈ 5.95 ns）
 */
uint32_t board_cycles_now(void);

/**
 * @brief 当前系统主频（Hz）
 */
uint32_t board_cpu_hz(void);

/**
 * @brief 周期数换算成微秒
 */
uint32_t board_cycles_to_us(uint32_t cycles);

/**
 * @brief 两段 DWT 计数的差值换算成微秒（自动处理 32 位回绕）
 */
uint32_t board_cycles_delta_to_us(uint32_t begin, uint32_t end);

#ifdef __cplusplus
}
#endif

#endif /* BSP_BOARD_H */
