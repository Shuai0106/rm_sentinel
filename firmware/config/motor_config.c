/**
  ******************************************************************************
  * @file    motor_config.c
  * @brief   S1 电机配置表 + 挂接/登记
  ******************************************************************************
  */
#include "motor_config.h"

#include <stddef.h>

#include "can_id_map.h"
#include "motor_dji.h"
#include "motor_dm.h"
#include "motor_drrobot.h"
#include "motor_mgr.h"

/** 反馈超时：三种电机的反馈都远快于此（DM 500 Hz 以上、DJI 1 kHz、大然参数轮询 ≥100 Hz） */
#define MOTOR_CFG_TIMEOUT_MS   50U

/** M3508 P36 行星减速比 3591/187；与 motor_dji.c 的 DJI_M3508_GEAR 同值 */
#define MOTOR_CFG_M3508_GEAR   19.2032085561f
/** M2006 P36 减速比；与 motor_dji.c 的 DJI_M2006_GEAR 同值 */
#define MOTOR_CFG_M2006_GEAR   36.0f
/** 大然 PITCH 的软件位置钳位：S1 用保守的 ±π rad，机械软限位在 S2 标定 */
#define MOTOR_CFG_PITCH_LIMIT  3.14159265f

/* 方向 dir：S1 已用上板小指令实测并填好确认过的电机。
 *   PITCH  +1 → 抬头（正目标使反馈位置增加）
 *   SMALL_YAW +1 → 左前方
 *   FRIC_L +1 → 弹丸向外；FRIC_R -1 → 取反后正目标也是弹丸向外
 * （原 FRIC_R +1 会把弹丸往里面带。）
 *   FEED +1 → 送弹方向
 *   FOLD（DM4310 放倒/支撑）+1 → 撑起云台
 * 大 YAW（DM4310）未实测，仍是初始 +1。改完重跑 test_motor_config。 */
static const motor_cfg_t k_motor_cfg[MOTOR_CFG_COUNT] =
{
    [MOTOR_CFG_BIG_YAW] =
    {
        .name        = "big_yaw",
        .kind        = MOTOR_KIND_DM4310,
        .can_bus     = CAN_BUS_DM_DR,
        .ctrl_id     = CANID_DM_YAW_BIG,
        .fb_id       = CANID_DM_YAW_BIG_FB,
        .mode        = MOTOR_MODE_MIT,
        .gear_ratio  = 1.0f,
        .dir         = 1.0f,
        .limit_min   = -DM4310_P_MAX_RAD,
        .limit_max   =  DM4310_P_MAX_RAD,
        .timeout_ms  = MOTOR_CFG_TIMEOUT_MS,
    },
    [MOTOR_CFG_FOLD] =
    {
        .name        = "fold",
        .kind        = MOTOR_KIND_DM4310,
        .can_bus     = CAN_BUS_DM_DR,
        .ctrl_id     = CANID_DM_FOLD,
        .fb_id       = CANID_DM_FOLD_FB,
        .mode        = MOTOR_MODE_MIT,
        .gear_ratio  = 1.0f,
        .dir         = 1.0f,   /* S1：正力矩 → 撑起云台 */
        .limit_min   = -DM4310_P_MAX_RAD,
        .limit_max   =  DM4310_P_MAX_RAD,
        .timeout_ms  = MOTOR_CFG_TIMEOUT_MS,
    },
    [MOTOR_CFG_PITCH] =
    {
        .name        = "pitch",
        .kind        = MOTOR_KIND_DR_PD01,
        .can_bus     = CAN_BUS_DM_DR,
        .ctrl_id     = CANID_DR_PITCH_BASE,
        .fb_id       = CANID_DR_PITCH_FB,
        .mode        = MOTOR_MODE_POSITION,
        .gear_ratio  = 1.0f,
        .dir         = 1.0f,
        .limit_min   = -MOTOR_CFG_PITCH_LIMIT,
        .limit_max   =  MOTOR_CFG_PITCH_LIMIT,
        .timeout_ms  = MOTOR_CFG_TIMEOUT_MS,
    },
    [MOTOR_CFG_SMALL_YAW] =
    {
        .name        = "small_yaw",
        .kind        = MOTOR_KIND_GM6020,
        .can_bus     = CAN_BUS_DJI,
        /* S1 实测：本机 GM6020 电流环已开（橙灯常亮，忽略了 0x1FF 电压帧），
         * 因此用 0x1FE 电流控制帧、±3A。若在 Assistant 关了电流环，改回
         * CANID_DJI_VOLTAGE_1_4 / MOTOR_MODE_VOLTAGE / ±24V。 */
        .ctrl_id     = CANID_GM6020_CURRENT_1_4,
        .fb_id       = CANID_GM6020_YAW_SMALL_FB,
        .mode        = MOTOR_MODE_CURRENT,
        .gear_ratio  = 1.0f,
        .dir         = 1.0f,
        .limit_min   = -3.0f,
        .limit_max   =  3.0f,
        .timeout_ms  = MOTOR_CFG_TIMEOUT_MS,
    },
    [MOTOR_CFG_FRIC_L] =
    {
        .name        = "fric_l",
        .kind        = MOTOR_KIND_M3508,
        .can_bus     = CAN_BUS_DJI,
        .ctrl_id     = CANID_DJI_CURRENT_1_4,
        .fb_id       = CANID_M3508_FRIC_L_FB,
        .mode        = MOTOR_MODE_CURRENT,
        .gear_ratio  = MOTOR_CFG_M3508_GEAR,
        .dir         = 1.0f,   /* S1：正电流 → 弹丸向外的方向 */
        .limit_min   = -20.0f,
        .limit_max   =  20.0f,
        .timeout_ms  = MOTOR_CFG_TIMEOUT_MS,
    },
    [MOTOR_CFG_FRIC_R] =
    {
        .name        = "fric_r",
        .kind        = MOTOR_KIND_M3508,
        .can_bus     = CAN_BUS_DJI,
        .ctrl_id     = CANID_DJI_CURRENT_1_4,
        .fb_id       = CANID_M3508_FRIC_R_FB,
        .mode        = MOTOR_MODE_CURRENT,
        .gear_ratio  = MOTOR_CFG_M3508_GEAR,
        .dir         = -1.0f,  /* S1：原来 +1 会把弹丸往内带；取反后正目标向外 */
        .limit_min   = -20.0f,
        .limit_max   =  20.0f,
        .timeout_ms  = MOTOR_CFG_TIMEOUT_MS,
    },
    [MOTOR_CFG_FEED] =
    {
        .name        = "feed",
        .kind        = MOTOR_KIND_M2006,
        .can_bus     = CAN_BUS_DJI,
        .ctrl_id     = CANID_DJI_CURRENT_1_4,
        .fb_id       = CANID_M2006_FEED_FB,
        .mode        = MOTOR_MODE_CURRENT,
        .gear_ratio  = MOTOR_CFG_M2006_GEAR,
        .dir         = 1.0f,   /* S1：正电流 → 送弹方向 */
        .limit_min   = -10.0f,
        .limit_max   =  10.0f,
        .timeout_ms  = MOTOR_CFG_TIMEOUT_MS,
    },
};

/** 7 个 motor_t 实例（约 0.7 KB）；由 motor_config_init_mask 初始化 */
static motor_t s_motor_inst[MOTOR_CFG_COUNT];

static bool cfg_id_valid(motor_cfg_id_t id)
{
    return ((uint32_t)id < MOTOR_CFG_COUNT) ? true : false;
}

const motor_cfg_t *motor_config_get(motor_cfg_id_t id)
{
    if (!cfg_id_valid(id))
    {
        return NULL;
    }
    return &k_motor_cfg[id];
}

motor_t *motor_config_motor(motor_cfg_id_t id)
{
    if (!cfg_id_valid(id))
    {
        return NULL;
    }
    return &s_motor_inst[id];
}

static bool attach_one(motor_cfg_id_t id)
{
    const motor_cfg_t *c = &k_motor_cfg[id];
    motor_t           *m = &s_motor_inst[id];
    bool               attached;

    motor_init_defaults(m, c->name, c->kind, c->can_bus, c->ctrl_id, c->fb_id,
                        c->gear_ratio, c->dir);
    m->mode       = c->mode;
    m->limit_min  = c->limit_min;
    m->limit_max  = c->limit_max;
    m->timeout_ms = c->timeout_ms;

    switch (c->kind)
    {
    case MOTOR_KIND_DM4310:
        attached = motor_dm_attach(m);
        break;
    case MOTOR_KIND_GM6020:
    case MOTOR_KIND_M3508:
    case MOTOR_KIND_M2006:
        attached = motor_dji_attach(m);
        break;
    case MOTOR_KIND_DR_PD01:
        attached = motor_drrobot_attach(m);
        break;
    default:
        attached = false;
        break;
    }

    if (!attached)
    {
        m->ops = NULL;
        return false;
    }

    if (!motor_mgr_register(m))
    {
        /* 驱动表里已挂上，但注册表失败；调用方下一次 init 会整体 reset */
        return false;
    }

    return true;
}

uint16_t motor_config_init_mask(uint32_t id_mask)
{
    uint16_t ok = 0U;
    uint16_t i;

    /* 每次初始化都整体复位，避免重复登记/残留旧状态 */
    motor_mgr_init();
    motor_dm_reset();
    motor_dji_reset();
    motor_drrobot_reset();
    for (i = 0U; i < MOTOR_CFG_COUNT; i++)
    {
        s_motor_inst[i].ops = NULL;
        motor_reset_state(&s_motor_inst[i]);
    }

    for (i = 0U; i < MOTOR_CFG_COUNT; i++)
    {
        if ((id_mask & (1UL << i)) == 0UL)
        {
            continue;
        }
        if (attach_one((motor_cfg_id_t)i))
        {
            ok++;
        }
    }

    return ok;
}

uint16_t motor_config_init_all(void)
{
    return motor_config_init_mask((1UL << MOTOR_CFG_COUNT) - 1UL);
}
