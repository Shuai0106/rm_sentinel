/**
  ******************************************************************************
  * @file    board.c
  * @brief   板级初始化与底层计时
  *
  * @note    DWT 周期计数器是整个工程最基础的可观测性设施：
  *          测 ISR 时长、测任务耗时、测控制周期抖动，全都依赖它。
  ******************************************************************************
  */
#include "board.h"
#include "main.h"

void board_init(void)
{
    /* 使能 DWT 与 ITM 的跟踪单元，否则 CYCCNT 不计数 */
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;

    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

uint32_t board_cycles_now(void)
{
    return DWT->CYCCNT;
}

uint32_t board_cpu_hz(void)
{
    return (uint32_t)SystemCoreClock;
}

uint32_t board_cycles_to_us(uint32_t cycles)
{
    const uint32_t mhz = SystemCoreClock / 1000000U;

    if (mhz == 0U)
    {
        return 0U;
    }

    return cycles / mhz;
}

uint32_t board_cycles_delta_to_us(uint32_t begin, uint32_t end)
{
    /* 无符号相减天然处理 32 位回绕 */
    return board_cycles_to_us(end - begin);
}
