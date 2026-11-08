/**
  ******************************************************************************
  * @file    main_app.c
  * @brief   应用层入口
  ******************************************************************************
  */
#include "main_app.h"

#include "board.h"
#include "build_info.h"
#include "usart.h"

#include <stdio.h>

/* 构建信息本体（内容来自 CMake 生成的 build_info.h） */
const build_info_t g_build_info =
{
    .version  = BUILD_VERSION_STR,
    .git_hash = BUILD_GIT_HASH,
    .board    = BUILD_BOARD,
    .epoch    = BUILD_EPOCH_STR,
};

void app_print_build_info(void)
{
    char line[96];
    int  n;

    n = snprintf(line, sizeof(line), "[INFO] boot: %s %s %s\r\n",
                 g_build_info.version, g_build_info.git_hash, g_build_info.board);

    if (n > 0)
    {
        /* 初始化阶段还没有 RTOS，直接用阻塞发送 */
        (void)HAL_UART_Transmit(&huart1, (uint8_t *)line, (uint16_t)n, 100U);
    }
}

void app_init(void)
{
    board_init();
    app_print_build_info();
}

void app_run(void)
{
    /* 目前为空。
     * 下一步会在这里启动 FreeRTOS 调度器，或在裸机阶段跑周期调度表。 */
}
