/**
  ******************************************************************************
  * @file    test_state.c
  * @brief   权威快照 / 看门狗 / 边沿事件 单元测试
  *
  * @note    重点验证两件事：
  *          1. 事件是**边沿**触发，持续状态不会反复产事件
  *          2. 上电第一帧不产生假边沿
  ******************************************************************************
  */
#include "state.h"
#include "decode.h"
#include "test_common.h"

#include <string.h>

static void put_u16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFFU);
    p[1] = (uint8_t)((v >> 8) & 0xFFU);
}

static frame_t mk_frame(uint16_t cmd, const uint8_t *data, uint16_t len)
{
    frame_t f;

    f.cmd_id = cmd;
    f.seq    = 0U;
    f.len    = len;
    f.data   = data;
    return f;
}

/* ---- 构造并投递各类型帧 ------------------------------------------------ */

static uint32_t send_status(referee_state_t *st, uint32_t now,
                            uint8_t chassis_on, uint16_t hp, uint16_t heat_limit)
{
    uint8_t d[REFEREE_LEN_ROBOT_STATUS];
    frame_t f;

    (void)memset(d, 0, sizeof(d));
    d[0] = 7U;
    d[1] = 1U;
    put_u16(&d[2], hp);
    put_u16(&d[4], 400U);
    put_u16(&d[6], 30U);
    put_u16(&d[8], heat_limit);
    put_u16(&d[10], 100U);
    d[16] = chassis_on ? 0x07U : 0x05U;   /* bit1 = 底盘电源 */

    f = mk_frame(REFEREE_CMD_ROBOT_STATUS, d, REFEREE_LEN_ROBOT_STATUS);
    return referee_state_on_frame(st, &f, now);
}

static uint32_t send_heat(referee_state_t *st, uint32_t now, uint16_t heat)
{
    uint8_t d[REFEREE_LEN_POWER_HEAT];
    frame_t f;

    (void)memset(d, 0, sizeof(d));
    put_u16(&d[8], 60U);
    put_u16(&d[10], heat);

    f = mk_frame(REFEREE_CMD_POWER_HEAT, d, REFEREE_LEN_POWER_HEAT);
    return referee_state_on_frame(st, &f, now);
}

static uint32_t send_game(referee_state_t *st, uint32_t now, uint8_t progress)
{
    uint8_t d[REFEREE_LEN_GAME_STATUS];
    frame_t f;

    (void)memset(d, 0, sizeof(d));
    d[0] = (uint8_t)((1U & 0x0FU) | ((progress & 0x0FU) << 4));
    put_u16(&d[1], 300U);

    f = mk_frame(REFEREE_CMD_GAME_STATUS, d, REFEREE_LEN_GAME_STATUS);
    return referee_state_on_frame(st, &f, now);
}

static uint32_t send_sentry(referee_state_t *st, uint32_t now, bool can_revive)
{
    uint8_t d[REFEREE_LEN_SENTRY_INFO];
    frame_t f;
    uint32_t info1 = can_revive ? (1UL << 19) : 0UL;

    (void)memset(d, 0, sizeof(d));
    d[0] = (uint8_t)(info1 & 0xFFU);
    d[1] = (uint8_t)((info1 >> 8) & 0xFFU);
    d[2] = (uint8_t)((info1 >> 16) & 0xFFU);
    d[3] = (uint8_t)((info1 >> 24) & 0xFFU);

    f = mk_frame(REFEREE_CMD_SENTRY_INFO, d, REFEREE_LEN_SENTRY_INFO);
    return referee_state_on_frame(st, &f, now);
}

/* ------------------------------------------------------------------ 用例 */

static void test_init_and_first_frame(void)
{
    referee_state_t st;

    referee_state_init(&st, 0U);
    CHECK(!referee_state_link_ok(&st));
    CHECK_EQ_HEX(st.frame_count, 0U);

    /* 第一帧 0x0201：链路通，但不产生 LINK_OK（上电不该报假事件） */
    CHECK_EQ_HEX(send_status(&st, 10U, true, 400U, 260U), 0U);
    CHECK(referee_state_link_ok(&st));
    CHECK_EQ_HEX(st.status.current_hp, 400U);
    CHECK_EQ_HEX(st.status.robot_id, 7U);
}

static void test_link_timeout_edge(void)
{
    referee_state_t st;
    uint32_t ev;

    referee_state_init(&st, 0U);
    (void)send_status(&st, 1000U, true, 400U, 260U);

    /* 超时前不报 */
    CHECK_EQ_HEX(referee_state_tick(&st, 1000U + REFEREE_LINK_TIMEOUT_MS), 0U);
    CHECK(referee_state_link_ok(&st));

    /* 超时后报一次 LINK_LOST */
    ev = referee_state_tick(&st, 1000U + REFEREE_LINK_TIMEOUT_MS + 1U);
    CHECK((ev & REF_EV_LINK_LOST) != 0U);
    CHECK(!referee_state_link_ok(&st));

    /* 再 tick 不重复报 */
    CHECK_EQ_HEX(referee_state_tick(&st, 5000U), 0U);

    /* 恢复后报一次 LINK_OK */
    ev = send_status(&st, 5001U, true, 400U, 260U);
    CHECK((ev & REF_EV_LINK_OK) != 0U);
    CHECK(referee_state_link_ok(&st));

    /* 继续正常帧不再报 */
    CHECK_EQ_HEX(send_status(&st, 5002U, true, 400U, 260U), 0U);
}

static void test_game_start_end_edges(void)
{
    referee_state_t st;
    uint32_t ev;

    referee_state_init(&st, 0U);

    /* 第一帧（准备阶段）：只 primed，不产事件 */
    CHECK_EQ_HEX(send_game(&st, 10U, REFEREE_GAME_PROGRESS_PREPARE), 0U);

    /* 进入比赛中 -> GAME_START */
    ev = send_game(&st, 20U, REFEREE_GAME_PROGRESS_RUNNING);
    CHECK((ev & REF_EV_GAME_START) != 0U);

    /* 再来一帧「比赛中」不重复报 */
    CHECK_EQ_HEX(send_game(&st, 30U, REFEREE_GAME_PROGRESS_RUNNING), 0U);

    /* 离开比赛中 -> GAME_END */
    ev = send_game(&st, 40U, REFEREE_GAME_PROGRESS_SETTLING);
    CHECK((ev & REF_EV_GAME_END) != 0U);
}

static void test_power_cutoff_edges(void)
{
    referee_state_t st;
    uint32_t ev;

    referee_state_init(&st, 0U);

    (void)send_status(&st, 10U, true, 400U, 260U);   /* primed，无事件 */

    /* 底盘电源被切 -> CUTOFF */
    ev = send_status(&st, 20U, false, 400U, 260U);
    CHECK((ev & REF_EV_POWER_CUTOFF) != 0U);

    /* 持续断电不重复报 */
    CHECK_EQ_HEX(send_status(&st, 30U, false, 400U, 260U), 0U);

    /* 恢复 -> RESTORED */
    ev = send_status(&st, 40U, true, 400U, 260U);
    CHECK((ev & REF_EV_POWER_RESTORED) != 0U);
}

static void test_hp_zero_edge(void)
{
    referee_state_t st;
    uint32_t ev;

    referee_state_init(&st, 0U);

    (void)send_status(&st, 10U, true, 400U, 260U);
    (void)send_status(&st, 20U, true, 120U, 260U);
    CHECK_EQ_HEX(referee_state_tick(&st, 20U), 0U);

    ev = send_status(&st, 30U, true, 0U, 260U);
    CHECK((ev & REF_EV_HP_ZERO) != 0U);

    /* 血量一直是 0，不重复报 */
    CHECK_EQ_HEX(send_status(&st, 40U, true, 0U, 260U), 0U);
}

static void test_heat_edges(void)
{
    referee_state_t st;
    uint32_t ev;

    referee_state_init(&st, 0U);

    /* 两个来源都要到齐才判热量 */
    (void)send_status(&st, 10U, true, 400U, 260U);
    CHECK_EQ_HEX(send_heat(&st, 20U, 100U), 0U);      /* 低于上限，无事件 */

    ev = send_heat(&st, 30U, 260U);                   /* 触及上限 */
    CHECK((ev & REF_EV_HEAT_OVER) != 0U);

    CHECK_EQ_HEX(send_heat(&st, 40U, 300U), 0U);      /* 持续超，不重复 */

    ev = send_heat(&st, 50U, 250U);                   /* 回落 */
    CHECK((ev & REF_EV_HEAT_CLEAR) != 0U);
}

static void test_revive_ready_edge(void)
{
    referee_state_t st;
    uint32_t ev;

    referee_state_init(&st, 0U);

    (void)send_sentry(&st, 10U, false);              /* primed，无事件 */
    ev = send_sentry(&st, 20U, true);
    CHECK((ev & REF_EV_REVIVE_READY) != 0U);

    CHECK_EQ_HEX(send_sentry(&st, 30U, true), 0U);   /* 持续可复活，不重复 */
}

static void test_unknown_cmd_and_bad_len(void)
{
    referee_state_t st;
    uint8_t junk[4] = { 1U, 2U, 3U, 4U };
    frame_t f;

    referee_state_init(&st, 0U);

    f = mk_frame(0x7777U, junk, 4U);
    CHECK_EQ_HEX(referee_state_on_frame(&st, &f, 10U), 0U);
    CHECK_EQ_HEX(st.unknown_cmd, 1U);

    /* 长度不足：解码失败但不应崩、不产事件 */
    f = mk_frame(REFEREE_CMD_ROBOT_STATUS, junk, 4U);
    CHECK_EQ_HEX(referee_state_on_frame(&st, &f, 20U), 0U);
    CHECK_EQ_HEX(st.decode_error, 1U);
    CHECK_EQ_HEX(st.frame_count, 2U);
}

static void test_null_safe(void)
{
    referee_state_t st;

    referee_state_init(&st, 0U);

    CHECK_EQ_HEX(referee_state_on_frame(NULL, NULL, 0U), 0U);
    CHECK_EQ_HEX(referee_state_on_frame(&st, NULL, 0U), 0U);
    CHECK_EQ_HEX(referee_state_tick(NULL, 0U), 0U);
    CHECK(!referee_state_link_ok(NULL));
}

int main(void)
{
    printf("run: state\n");
    test_init_and_first_frame();
    test_link_timeout_edge();
    test_game_start_end_edges();
    test_power_cutoff_edges();
    test_hp_zero_edge();
    test_heat_edges();
    test_revive_ready_edge();
    test_unknown_cmd_and_bad_len();
    test_null_safe();
    TEST_SUITE_REPORT("state");
}
