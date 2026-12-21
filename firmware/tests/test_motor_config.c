/**
  ******************************************************************************
  * @file    test_motor_config.c
  * @brief   S1 电机配置表测试：ID/总线/模式/减速比/限位/挂接/登记
  ******************************************************************************
  */
#include "motor_config.h"
#include "can_id_map.h"
#include "motor_dji.h"
#include "motor_dm.h"
#include "motor_drrobot.h"
#include "motor_mgr.h"
#include "test_common.h"

#include <math.h>
#include <string.h>

/* ------------------------------------------------------------ 假发送 */
static int s_tx_calls = 0;

static bool fake_tx(uint8_t bus, uint16_t std_id, const uint8_t *data, uint8_t len)
{
    (void)bus;
    (void)std_id;
    (void)data;
    (void)len;
    s_tx_calls++;
    return true;
}

static void install_tx(void)
{
    motor_dm_set_tx(fake_tx);
    motor_dji_set_tx(fake_tx);
    motor_drrobot_set_tx(fake_tx);
}

static void check_cfg(motor_cfg_id_t id, const char *name, motor_kind_t kind,
                      uint8_t bus, uint16_t ctrl, uint16_t fb, motor_mode_t mode)
{
    const motor_cfg_t *c = motor_config_get(id);

    CHECK(c != NULL);
    if (c == NULL)
    {
        return;
    }
    CHECK(strcmp(c->name, name) == 0);
    CHECK(c->kind == kind);
    CHECK(c->can_bus == bus);
    CHECK(c->ctrl_id == ctrl);
    CHECK(c->fb_id == fb);
    CHECK(c->mode == mode);
    CHECK((c->dir == 1.0f) || (c->dir == -1.0f));
    CHECK((c->gear_ratio > 0.0f) && isfinite(c->gear_ratio));
    CHECK((c->limit_min < c->limit_max) && isfinite(c->limit_min) && isfinite(c->limit_max));
    CHECK(c->timeout_ms > 0U);
}

static void test_table(void)
{
    CHECK(MOTOR_CFG_COUNT == 7U);
    CHECK(motor_config_get((motor_cfg_id_t)MOTOR_CFG_COUNT) == NULL);
    CHECK(motor_config_get((motor_cfg_id_t)99) == NULL);
    CHECK(motor_config_motor((motor_cfg_id_t)99) == NULL);

    check_cfg(MOTOR_CFG_BIG_YAW, "big_yaw", MOTOR_KIND_DM4310,
              CAN_BUS_DM_DR, CANID_DM_YAW_BIG, CANID_DM_YAW_BIG_FB, MOTOR_MODE_MIT);
    check_cfg(MOTOR_CFG_FOLD, "fold", MOTOR_KIND_DM4310,
              CAN_BUS_DM_DR, CANID_DM_FOLD, CANID_DM_FOLD_FB, MOTOR_MODE_MIT);
    check_cfg(MOTOR_CFG_PITCH, "pitch", MOTOR_KIND_DR_PD01,
              CAN_BUS_DM_DR, CANID_DR_PITCH_BASE, CANID_DR_PITCH_FB, MOTOR_MODE_POSITION);
    check_cfg(MOTOR_CFG_SMALL_YAW, "small_yaw", MOTOR_KIND_GM6020,
              CAN_BUS_DJI, CANID_GM6020_CURRENT_1_4, CANID_GM6020_YAW_SMALL_FB,
              MOTOR_MODE_CURRENT);
    check_cfg(MOTOR_CFG_FRIC_L, "fric_l", MOTOR_KIND_M3508,
              CAN_BUS_DJI, CANID_DJI_CURRENT_1_4, CANID_M3508_FRIC_L_FB,
              MOTOR_MODE_CURRENT);
    check_cfg(MOTOR_CFG_FRIC_R, "fric_r", MOTOR_KIND_M3508,
              CAN_BUS_DJI, CANID_DJI_CURRENT_1_4, CANID_M3508_FRIC_R_FB,
              MOTOR_MODE_CURRENT);
    check_cfg(MOTOR_CFG_FEED, "feed", MOTOR_KIND_M2006,
              CAN_BUS_DJI, CANID_DJI_CURRENT_1_4, CANID_M2006_FEED_FB,
              MOTOR_MODE_CURRENT);
}

static void test_units_and_limits(void)
{
    const motor_cfg_t *c;

    c = motor_config_get(MOTOR_CFG_BIG_YAW);
    CHECK(fabsf(c->gear_ratio - 1.0f) < 1e-6f);
    CHECK(fabsf(c->limit_max - DM4310_P_MAX_RAD) < 1e-6f);
    CHECK(fabsf(c->limit_min + DM4310_P_MAX_RAD) < 1e-6f);

    c = motor_config_get(MOTOR_CFG_FOLD);
    CHECK(fabsf(c->gear_ratio - 1.0f) < 1e-6f);
    CHECK(fabsf(c->limit_max - DM4310_P_MAX_RAD) < 1e-6f);
    CHECK(c->dir == 1.0f);            /* S1 实测：正力矩 → 撑起云台 */

    c = motor_config_get(MOTOR_CFG_PITCH);
    CHECK(fabsf(c->gear_ratio - 1.0f) < 1e-6f);
    CHECK(fabsf(c->limit_max - 3.14159265f) < 1e-6f);
    CHECK(c->dir == 1.0f);            /* S1 实测：正 → 抬头 */

    c = motor_config_get(MOTOR_CFG_SMALL_YAW);
    CHECK(fabsf(c->gear_ratio - 1.0f) < 1e-6f);
    /* 电流环已开（S1 实测橙灯）：0x1FE 电流控制，±3A */
    CHECK(c->ctrl_id == CANID_GM6020_CURRENT_1_4);
    CHECK(c->mode == MOTOR_MODE_CURRENT);
    CHECK(fabsf(c->limit_max - 3.0f) < 1e-6f);
    CHECK(fabsf(c->limit_min + 3.0f) < 1e-6f);
    CHECK(c->dir == 1.0f);            /* S1 实测：正 → 左前方 */

    c = motor_config_get(MOTOR_CFG_FRIC_L);
    CHECK(fabsf(c->gear_ratio - (3591.0f / 187.0f)) < 1e-3f);
    CHECK(fabsf(c->limit_max - 20.0f) < 1e-6f);
    CHECK(fabsf(c->limit_min + 20.0f) < 1e-6f);
    CHECK(c->dir == 1.0f);            /* S1 实测：正 → 弹丸向外 */

    c = motor_config_get(MOTOR_CFG_FRIC_R);
    CHECK(fabsf(c->gear_ratio - (3591.0f / 187.0f)) < 1e-3f);
    CHECK(c->dir == -1.0f);           /* S1 实测：原来 +1 往内带，取反后正 → 向外 */

    c = motor_config_get(MOTOR_CFG_FEED);
    CHECK(fabsf(c->gear_ratio - 36.0f) < 1e-6f);
    CHECK(fabsf(c->limit_max - 10.0f) < 1e-6f);
    CHECK(fabsf(c->limit_min + 10.0f) < 1e-6f);
    CHECK(c->dir == 1.0f);            /* S1 实测：正 → 送弹方向 */
}

static void test_feedback_ids_unique(void)
{
    uint16_t i;
    uint16_t j;

    for (i = 0U; i < MOTOR_CFG_COUNT; i++)
    {
        const motor_cfg_t *a = motor_config_get((motor_cfg_id_t)i);
        for (j = (uint16_t)(i + 1U); j < MOTOR_CFG_COUNT; j++)
        {
            const motor_cfg_t *b = motor_config_get((motor_cfg_id_t)j);

            /* 同一总线上的反馈 ID 不能重复，否则一帧会被两个电机解析 */
            if (a->can_bus == b->can_bus)
            {
                CHECK(a->fb_id != b->fb_id);
            }
            /* 控制帧 ID 与反馈帧 ID 不能撞（避免自己发的控制帧被当反馈） */
            CHECK(a->ctrl_id != b->fb_id);
            CHECK(b->ctrl_id != a->fb_id);
        }
    }
}

static void test_init_mask_single(void)
{
    motor_t *m;
    const motor_cfg_t *c;
    const uint32_t fold_bit = (1UL << (uint32_t)MOTOR_CFG_FOLD);

    install_tx();
    s_tx_calls = 0;

    CHECK(motor_config_init_mask(fold_bit) == 1U);
    CHECK(s_tx_calls == 0);                  /* attach/register 不应发任何帧 */
    CHECK(motor_mgr_count() == 1U);
    CHECK(motor_dm_count() == 1U);
    CHECK(motor_dji_count() == 0U);
    CHECK(motor_drrobot_count() == 0U);

    m = motor_config_motor(MOTOR_CFG_FOLD);
    c = motor_config_get(MOTOR_CFG_FOLD);
    CHECK(m != NULL);
    CHECK(c != NULL);
    CHECK(m->ops != NULL);
    CHECK(m->kind == MOTOR_KIND_DM4310);
    CHECK(m->mode == MOTOR_MODE_MIT);
    CHECK(m->can_bus == c->can_bus);
    CHECK(m->ctrl_id == c->ctrl_id);
    CHECK(m->fb_id == c->fb_id);
    CHECK(m->dir == c->dir);
    CHECK(m->limit_max == c->limit_max);
    CHECK(m->timeout_ms == c->timeout_ms);
    CHECK(motor_mgr_find(CAN_BUS_DM_DR, CANID_DM_FOLD_FB) == m);
    CHECK(motor_mgr_find(CAN_BUS_DM_DR, CANID_DM_YAW_BIG_FB) == NULL);
    CHECK(motor_mgr_find(CAN_BUS_DJI, CANID_GM6020_YAW_SMALL_FB) == NULL);

    /* 未选中的电机不挂驱动、不登记 */
    CHECK(motor_config_motor(MOTOR_CFG_BIG_YAW)->ops == NULL);
    CHECK(motor_config_motor(MOTOR_CFG_PITCH)->ops == NULL);
    CHECK(motor_config_motor(MOTOR_CFG_SMALL_YAW)->ops == NULL);
    CHECK(motor_config_motor(MOTOR_CFG_FEED)->ops == NULL);

    /* 空掩码只清空 */
    CHECK(motor_config_init_mask(0UL) == 0U);
    CHECK(motor_mgr_count() == 0U);
    CHECK(motor_dm_count() == 0U);
    CHECK(motor_config_motor(MOTOR_CFG_FOLD)->ops == NULL);
}

static void test_init_all(void)
{
    uint32_t i;

    install_tx();
    s_tx_calls = 0;

    CHECK(motor_config_init_all() == MOTOR_CFG_COUNT);
    CHECK(s_tx_calls == 0);
    CHECK(motor_mgr_count() == MOTOR_CFG_COUNT);
    CHECK(motor_dm_count() == 2U);
    CHECK(motor_dji_count() == 4U);
    CHECK(motor_drrobot_count() == 1U);

    for (i = 0U; i < MOTOR_CFG_COUNT; i++)
    {
        motor_t *m = motor_config_motor((motor_cfg_id_t)i);
        const motor_cfg_t *c = motor_config_get((motor_cfg_id_t)i);

        CHECK(m->ops != NULL);
        CHECK(m->mode == c->mode);
        CHECK(m->can_bus == c->can_bus);
        CHECK(m->ctrl_id == c->ctrl_id);
        CHECK(m->fb_id == c->fb_id);       /* 大然 attach 后的 fb_id 也必须一致 */
        CHECK(m->gear_ratio == c->gear_ratio);
        CHECK(m->dir == c->dir);
        CHECK(m->limit_min == c->limit_min);
        CHECK(m->limit_max == c->limit_max);
        CHECK(motor_mgr_find(c->can_bus, c->fb_id) == m);
    }

    /* 再次整表初始化应复位后仍为 7 个（不是 14 个 / 不是失败） */
    CHECK(motor_config_init_all() == MOTOR_CFG_COUNT);
    CHECK(motor_mgr_count() == MOTOR_CFG_COUNT);
    CHECK(motor_dm_count() == 2U);
    CHECK(motor_dji_count() == 4U);
}

static void test_config_limits_are_clamped(void)
{
    uint32_t i;

    CHECK(motor_config_init_all() == MOTOR_CFG_COUNT);

    for (i = 0U; i < MOTOR_CFG_COUNT; i++)
    {
        motor_t *m = motor_config_motor((motor_cfg_id_t)i);
        const motor_cfg_t *c = motor_config_get((motor_cfg_id_t)i);

        CHECK(motor_set(m, 1.0e6f));
        CHECK(m->cmd == c->limit_max);

        CHECK(motor_set(m, -1.0e6f));
        CHECK(m->cmd == c->limit_min);
    }

    /* DM4310 的 MIT 位置目标走同一 limit 钳位 */
    {
        motor_t *dm = motor_config_motor(MOTOR_CFG_FOLD);
        const motor_cfg_t *c = motor_config_get(MOTOR_CFG_FOLD);

        CHECK(motor_set_mit(dm, 1.0e6f, 0.0f, 0.0f, 0.0f, 0.0f));
        CHECK(dm->cmd == c->limit_max);
        CHECK(motor_set_mit(dm, -1.0e6f, 0.0f, 0.0f, 0.0f, 0.0f));
        CHECK(dm->cmd == c->limit_min);
    }
}

int main(void)
{
    printf("run: motor_config\n");
    test_table();
    test_units_and_limits();
    test_feedback_ids_unique();
    test_init_mask_single();
    test_init_all();
    test_config_limits_are_clamped();
    TEST_SUITE_REPORT("motor_config");
}
