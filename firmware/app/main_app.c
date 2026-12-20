/**
  ******************************************************************************
  * @file    main_app.c
  * @brief   应用层入口
  ******************************************************************************
  */
#include "main_app.h"

#include "board.h"
#include "build_info.h"
#include "can_drv.h"
#include "fault.h"
#include "log.h"
#include "main.h"
#include "motor_dji.h"
#include "motor_dm.h"
#include "motor_drrobot.h"
#include "motor_mgr.h"

#undef  LOG_TAG
#define LOG_TAG "app"

/* 编译期为 1 时，启动后主动触发一次异常，用于验证 HardFault 现场是否正常。
 * 验证完请改回 0。 */
#ifndef APP_FAULT_SELFTEST
#define APP_FAULT_SELFTEST      0
#endif

/** 构建信息本体（内容来自 CMake 生成的 build_info.h） */
const build_info_t g_build_info =
{
    .version  = BUILD_VERSION_STR,
    .git_hash = BUILD_GIT_HASH,
    .board    = BUILD_BOARD,
    .epoch    = BUILD_EPOCH_STR,
};

void app_print_build_info(void)
{
    (void)log_printf(LOG_LVL_INFO, "app", "boot: %s %s %s",
                     g_build_info.version, g_build_info.git_hash, g_build_info.board);
}

#if (APP_FAULT_SELFTEST == 1)
/**
 * @brief 故意触发异常，用于验证故障现场输出
 * @note  读未映射的外设区地址 -> BusFault -> 打印 PC 后停机
 */
static void app_fault_selftest(void)
{
    LOG_W("fault selftest: 即将触发 BusFault（这是预期行为）");
    (void)*(volatile uint32_t *)0xE1000000UL;
}
#endif

void app_init(void)
{
    board_init();

    /* 打开独立异常，越界/未对齐等问题能给出比 HardFault 更精确的现场 */
    fault_init();
    log_init();

    app_print_build_info();

    LOG_I("cpu: %lu Hz", (unsigned long)board_cpu_hz());

    motor_mgr_init();

    if (can_drv_init())
    {
        motor_dji_set_tx(can_drv_tx);
        motor_dm_set_tx(can_drv_tx);
        motor_drrobot_set_tx(can_drv_tx);
        LOG_I("can: started");
    }
    else
    {
        LOG_E("can: init failed");
    }

#if (APP_FAULT_SELFTEST == 1)
    app_fault_selftest();
#endif
}

void app_run(void)
{
    uint32_t       now_ms = HAL_GetTick();
    can_rx_frame_t frame;

    while (can_drv_receive(&frame))
    {
        (void)motor_mgr_dispatch(frame.bus, frame.id, frame.data, frame.len, now_ms);
    }

    motor_mgr_tick(now_ms);

    /* 大然参数轮询：内部会按 2 ms 间隔限速；没有登记电机时为空操作 */
    motor_drrobot_poll(now_ms);
}
