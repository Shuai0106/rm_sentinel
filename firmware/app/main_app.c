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
#include "motor_config.h"
#include "s1_motor_test.h"

/* S0 临时调试：上板验证 CAN1/CAN2 收帧链路用。
 * 置 1 时打印每路出现的新 ID、每 2 s 的取帧计数/丢帧计数，以及 ESR 变化。
 * 仅用于 S0 上板验证，不是正式功能；验证完置回 0。 */
#ifndef APP_CAN_DEBUG
#define APP_CAN_DEBUG           0
#endif

#if (APP_CAN_DEBUG == 1)
#include "can.h"
#endif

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

#if (APP_CAN_DEBUG == 1)
#define APP_CAN_DBG_PERIOD_MS   2000U

typedef struct
{
    uint32_t rx_frames;   /* 主循环从 can_drv 队列取出的帧数 */
    uint16_t ids[8];      /* 记录出现过的不同 ID（用于对照 ID 表） */
    uint8_t  id_count;
    bool     id_overflow;
} app_can_dbg_bus_t;

static app_can_dbg_bus_t s_can_dbg[2];
static uint32_t s_can_dbg_last_ms;
static uint32_t s_can_dbg_last_esr1;
static uint32_t s_can_dbg_last_esr2;

static void app_can_dbg_init(void)
{
    s_can_dbg[0].rx_frames = 0U;
    s_can_dbg[0].id_count = 0U;
    s_can_dbg[0].id_overflow = false;
    s_can_dbg[1] = s_can_dbg[0];
    s_can_dbg_last_ms = HAL_GetTick();
    s_can_dbg_last_esr1 = 0U;
    s_can_dbg_last_esr2 = 0U;
}

static void app_can_dbg_on_frame(const can_rx_frame_t *f)
{
    app_can_dbg_bus_t *d;
    uint8_t i;

    if ((f->bus != 1U) && (f->bus != 2U))
    {
        return;
    }

    d = &s_can_dbg[f->bus - 1U];
    d->rx_frames++;

    for (i = 0U; i < d->id_count; i++)
    {
        if (d->ids[i] == f->id)
        {
            return;
        }
    }

    /* 每路出现新 ID 时打印一次，作为收到标准帧和对照 ID 表的直接证据 */
    if (d->id_count < (uint8_t)(sizeof(d->ids) / sizeof(d->ids[0])))
    {
        d->ids[d->id_count] = f->id;
        d->id_count++;
        LOG_I("can%u id=0x%03X len=%u",
              (unsigned)f->bus, (unsigned)f->id, (unsigned)f->len);
    }
    else if (!d->id_overflow)
    {
        d->id_overflow = true;
        LOG_W("can%u more ids not listed", (unsigned)f->bus);
    }
}

static void app_can_dbg_tick(uint32_t now_ms)
{
    uint32_t esr1;
    uint32_t esr2;

    esr1 = hcan1.Instance->ESR;
    esr2 = hcan2.Instance->ESR;

    /* 错误状态在两次周期打印之间发生变化时立即告警（LEC/TEC/REC 都看得到） */
    if ((esr1 != s_can_dbg_last_esr1) || (esr2 != s_can_dbg_last_esr2))
    {
        s_can_dbg_last_esr1 = esr1;
        s_can_dbg_last_esr2 = esr2;
        LOG_W("can esr1=0x%08lX esr2=0x%08lX",
              (unsigned long)esr1, (unsigned long)esr2);
    }

    if ((uint32_t)(now_ms - s_can_dbg_last_ms) < APP_CAN_DBG_PERIOD_MS)
    {
        return;
    }
    s_can_dbg_last_ms = now_ms;

    LOG_I("can rx1=%lu rx2=%lu drop=%lu esr1=0x%08lX esr2=0x%08lX",
          (unsigned long)s_can_dbg[0].rx_frames,
          (unsigned long)s_can_dbg[1].rx_frames,
          (unsigned long)can_drv_rx_drop_count(),
          (unsigned long)esr1,
          (unsigned long)esr2);
}
#endif /* APP_CAN_DEBUG */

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
        uint16_t motor_count;

        motor_dji_set_tx(can_drv_tx);
        motor_dm_set_tx(can_drv_tx);
        motor_drrobot_set_tx(can_drv_tx);

#if (APP_S1_TEST_MOTOR != 0)
        /* S1：只登记被测的那一个电机，其他电机不进驱动表，flush 不会给它们发帧 */
        motor_count = motor_config_init_mask(1UL << (APP_S1_TEST_MOTOR - 1));
        LOG_I("can: started (S1 single motor sel=%u)", (unsigned)APP_S1_TEST_MOTOR);
#else
        /* 正式配置：7 个电机全部登记（只登记/解析反馈，不调用 flush，不会出力） */
        motor_count = motor_config_init_all();
        LOG_I("can: started");
#endif
        LOG_I("motors: %u/%u", (unsigned)motor_count, (unsigned)MOTOR_CFG_COUNT);
        if (motor_count == 0U)
        {
            LOG_E("motors: none registered (config error)");
        }
    }
    else
    {
        LOG_E("can: init failed");
    }

#if (APP_CAN_DEBUG == 1)
    app_can_dbg_init();
#endif

#if (APP_S1_TEST_MOTOR != 0)
    s1_test_init();
#endif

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
#if (APP_S1_TEST_MOTOR != 0)
        s1_test_on_frame(frame.bus, frame.id, frame.data, frame.len);
#endif
#if (APP_CAN_DEBUG == 1)
        app_can_dbg_on_frame(&frame);
#endif
    }

#if (APP_CAN_DEBUG == 1)
    app_can_dbg_tick(now_ms);
#endif

#if (APP_S1_TEST_MOTOR != 0)
    s1_test_poll(now_ms);
#endif

    motor_mgr_tick(now_ms);

    /* 大然参数轮询：内部会按 2 ms 间隔限速；没有登记电机时为空操作 */
    motor_drrobot_poll(now_ms);

#if (APP_S1_TEST_MOTOR != 0)
    s1_test_tick(now_ms);
#endif
}
