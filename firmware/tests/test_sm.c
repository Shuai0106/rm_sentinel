/**
  ******************************************************************************
  * @file    test_sm.c
  * @brief   状态机引擎 + 哨兵迁移表 单元测试
  *
  * @note    状态机是纯函数，所以这里能测得很彻底：
  *          不光测「走对没有」，还穷举所有 (状态, 事件) 组合保证不崩、不越界。
  ******************************************************************************
  */
#include "sm_core.h"
#include "sm_sentry.h"
#include "test_common.h"

#include <string.h>

/* ------------------------------------------------------------ 引擎基础 */

/* 一个最小的测试用状态机：A --EV_GO--> B --EV_BACK--> A */
#define TS_A    0U
#define TS_B    1U
#define TS_C    2U

#define T_EV_GO     1U
#define T_EV_BACK   2U
#define T_EV_BLOCK  3U

static int g_enter_c_count = 0;

static void on_enter_c(sm_machine_t *m, void *ctx)
{
    (void)m;
    (void)ctx;
    g_enter_c_count++;
}

/* 守卫：只有 ctx 指向的 bool 为 true 才放行 */
static bool guard_flag(const sm_machine_t *m, const void *ctx)
{
    (void)m;
    return (ctx != NULL) && (*(const bool *)ctx);
}

static const sm_state_def_t k_test_states[] =
{
    { TS_A, "A", TS_A,         0U, NULL },
    { TS_B, "B", TS_C,      1000U, NULL },
    { TS_C, "C", SM_STATE_NONE, 0U, on_enter_c },
};

static const sm_trans_def_t k_test_trans[] =
{
    { TS_A, T_EV_GO,    TS_B, NULL },
    { TS_B, T_EV_BACK,  TS_A, NULL },
    { TS_A, T_EV_BLOCK, TS_C, guard_flag },   /* 被守卫拦下时不应迁移 */
    { TS_B, T_EV_BLOCK, TS_A, guard_flag },
};

static const sm_def_t k_test_def =
{
    k_test_states, (uint16_t)(sizeof(k_test_states) / sizeof(k_test_states[0])),
    k_test_trans,  (uint16_t)(sizeof(k_test_trans) / sizeof(k_test_trans[0])),
};

static void test_engine_basic(void)
{
    sm_machine_t m;

    sm_init(&m, &k_test_def, TS_A, 0U);
    CHECK_EQ_HEX(sm_state(&m), TS_A);
    CHECK(strcmp(sm_state_name(&m), "A") == 0);

    CHECK(sm_dispatch(&m, T_EV_GO, 10U, NULL));
    CHECK_EQ_HEX(sm_state(&m), TS_B);

    CHECK(sm_dispatch(&m, T_EV_BACK, 20U, NULL));
    CHECK_EQ_HEX(sm_state(&m), TS_A);

    /* 无关事件不动 */
    CHECK(!sm_dispatch(&m, 999U, 30U, NULL));
    CHECK_EQ_HEX(sm_state(&m), TS_A);
}

static void test_engine_guard(void)
{
    sm_machine_t m;
    bool flag_false = false;
    bool flag_true  = true;

    sm_init(&m, &k_test_def, TS_A, 0U);

    /* 守卫不通过：不迁移 */
    CHECK(!sm_dispatch(&m, T_EV_BLOCK, 10U, &flag_false));
    CHECK_EQ_HEX(sm_state(&m), TS_A);
    CHECK_EQ_HEX(m.rejected_count, 1U);

    /* 守卫通过：迁移 */
    CHECK(sm_dispatch(&m, T_EV_BLOCK, 20U, &flag_true));
    CHECK_EQ_HEX(sm_state(&m), TS_C);
    CHECK_EQ_HEX(g_enter_c_count, 1);       /* 进入动作被调用一次 */
}

static void test_engine_timeout(void)
{
    sm_machine_t m;

    sm_init(&m, &k_test_def, TS_A, 0U);
    (void)sm_dispatch(&m, T_EV_GO, 100U, NULL);
    CHECK_EQ_HEX(sm_state(&m), TS_B);

    /* B 的超时是 1000 ms，从进入时刻 100 算 */
    CHECK(!sm_tick_timeout(&m, 1099U, NULL));
    CHECK_EQ_HEX(sm_state(&m), TS_B);

    CHECK(sm_tick_timeout(&m, 1100U, NULL));
    CHECK_EQ_HEX(sm_state(&m), TS_C);

    /* C 没设超时，不应再动 */
    CHECK(!sm_tick_timeout(&m, 99999U, NULL));
    CHECK_EQ_HEX(sm_state(&m), TS_C);
}

static void test_engine_force(void)
{
    sm_machine_t m;

    sm_init(&m, &k_test_def, TS_A, 0U);

    CHECK(!sm_force(&m, 12345U, 10U, NULL));   /* 不存在 */
    CHECK( sm_force(&m, TS_C, 20U, NULL));
    CHECK_EQ_HEX(sm_state(&m), TS_C);
    CHECK_EQ_HEX(sm_time_in_state(&m, 120U), 100U);
}

static void test_engine_null_safe(void)
{
    sm_machine_t m;

    CHECK(!sm_dispatch(NULL, T_EV_GO, 0U, NULL));
    CHECK(!sm_tick_timeout(NULL, 0U, NULL));
    CHECK_EQ_HEX(sm_state(NULL), SM_STATE_NONE);

    sm_init(&m, NULL, TS_A, 0U);
    CHECK(!sm_dispatch(&m, T_EV_GO, 0U, NULL));
}

/* -------------------------------------------------------- 哨兵迁移表 */

static void test_sentry_match_flow(void)
{
    sm_machine_t m;
    sm_sentry_ctx_t c;

    (void)memset(&c, 0, sizeof(c));

    sm_init(&m, sm_sentry_def(), SM_SENTRY_IDLE, 0U);
    CHECK_EQ_HEX(sm_state(&m), SM_SENTRY_IDLE);

    /* 开赛 -> 巡逻 */
    CHECK(sm_dispatch(&m, SM_EV_GAME_START, 10U, &c));
    CHECK_EQ_HEX(sm_state(&m), SM_SENTRY_PATROL);

    /* 发现目标但打不了（没目标/不能开火）-> 索敌 */
    CHECK(sm_dispatch(&m, SM_EV_TARGET_FOUND, 20U, &c));
    CHECK_EQ_HEX(sm_state(&m), SM_SENTRY_SEARCH);

    /* 条件齐了 -> 交战 */
    c.target_valid = true;
    c.can_shoot    = true;
    c.nav_ok       = true;
    CHECK(sm_dispatch(&m, SM_EV_TARGET_FOUND, 30U, &c));
    CHECK_EQ_HEX(sm_state(&m), SM_SENTRY_ENGAGE);

    /* 目标丢失 -> 索敌 */
    CHECK(sm_dispatch(&m, SM_EV_TARGET_LOST, 40U, &c));
    CHECK_EQ_HEX(sm_state(&m), SM_SENTRY_SEARCH);
}

static void test_sentry_engage_timeout(void)
{
    sm_machine_t m;
    sm_sentry_ctx_t c;

    (void)memset(&c, 0, sizeof(c));
    c.target_valid = true;
    c.can_shoot    = true;
    c.nav_ok       = true;

    sm_init(&m, sm_sentry_def(), SM_SENTRY_ENGAGE, 0U);

    /* 交战超时 8 s，但只要有目标就该一直待着（由上层不断投递事件维持） */
    CHECK(!sm_tick_timeout(&m, 7999U, &c));
    CHECK_EQ_HEX(sm_state(&m), SM_SENTRY_ENGAGE);
    CHECK(sm_tick_timeout(&m, 8000U, &c));
    CHECK_EQ_HEX(sm_state(&m), SM_SENTRY_SEARCH);
}

static void test_sentry_search_timeout_to_patrol(void)
{
    sm_machine_t m;
    sm_sentry_ctx_t c;

    (void)memset(&c, 0, sizeof(c));

    sm_init(&m, sm_sentry_def(), SM_SENTRY_SEARCH, 0U);
    CHECK(!sm_tick_timeout(&m, 14999U, &c));
    CHECK(sm_tick_timeout(&m, 15000U, &c));
    CHECK_EQ_HEX(sm_state(&m), SM_SENTRY_PATROL);
}

static void test_sentry_safety_overrides_everything(void)
{
    uint16_t s;
    sm_machine_t m;
    sm_sentry_ctx_t c;

    (void)memset(&c, 0, sizeof(c));

    /* 任意状态投 SAFETY_TRIP 都必须进 SAFE */
    for (s = SM_SENTRY_SAFE; s <= SM_SENTRY_TELEOP; s++)
    {
        sm_init(&m, sm_sentry_def(), s, 0U);
        CHECK(sm_dispatch(&m, SM_EV_SAFETY_TRIP, 10U, &c));
        CHECK_EQ_HEX(sm_state(&m), SM_SENTRY_SAFE);
    }
}

static void test_sentry_manual_needs_permission(void)
{
    sm_machine_t m;
    sm_sentry_ctx_t c;

    (void)memset(&c, 0, sizeof(c));

    sm_init(&m, sm_sentry_def(), SM_SENTRY_PATROL, 0U);

    /* 比赛期不允许人工接管 */
    CHECK(!sm_dispatch(&m, SM_EV_CMD_TELEOP, 10U, &c));
    CHECK_EQ_HEX(sm_state(&m), SM_SENTRY_PATROL);

    /* 赛前调试允许 */
    c.manual_allowed = true;
    CHECK(sm_dispatch(&m, SM_EV_CMD_TELEOP, 20U, &c));
    CHECK_EQ_HEX(sm_state(&m), SM_SENTRY_TELEOP);

    /* 退出接管 */
    CHECK(sm_dispatch(&m, SM_EV_CMD_AUTO, 30U, &c));
    CHECK_EQ_HEX(sm_state(&m), SM_SENTRY_IDLE);
}

static void test_sentry_terrain(void)
{
    sm_machine_t m;
    sm_sentry_ctx_t c;

    (void)memset(&c, 0, sizeof(c));

    sm_init(&m, sm_sentry_def(), SM_SENTRY_PATROL, 0U);

    /* 地形不可通过时，TERRAIN_ENTER 被守卫拦下 */
    CHECK(!sm_dispatch(&m, SM_EV_TERRAIN_ENTER, 10U, &c));
    CHECK_EQ_HEX(sm_state(&m), SM_SENTRY_PATROL);

    c.terrain_ok = true;
    CHECK(sm_dispatch(&m, SM_EV_TERRAIN_ENTER, 20U, &c));
    CHECK_EQ_HEX(sm_state(&m), SM_SENTRY_TRAVERSE);

    /* 过完 -> 索敌 */
    CHECK(sm_dispatch(&m, SM_EV_TERRAIN_DONE, 30U, &c));
    CHECK_EQ_HEX(sm_state(&m), SM_SENTRY_SEARCH);

    /* 卡住 -> 直接安全态 */
    sm_init(&m, sm_sentry_def(), SM_SENTRY_TRAVERSE, 0U);
    CHECK(sm_dispatch(&m, SM_EV_TERRAIN_STUCK, 40U, &c));
    CHECK_EQ_HEX(sm_state(&m), SM_SENTRY_SAFE);
}

static void test_sentry_traverse_timeout_to_safe(void)
{
    sm_machine_t m;
    sm_sentry_ctx_t c;

    (void)memset(&c, 0, sizeof(c));
    c.terrain_ok = true;

    sm_init(&m, sm_sentry_def(), SM_SENTRY_TRAVERSE, 0U);

    /* 过障 10 s 还没完成 = 卡住，回安全态 */
    CHECK(!sm_tick_timeout(&m, 9999U, &c));
    CHECK(sm_tick_timeout(&m, 10000U, &c));
    CHECK_EQ_HEX(sm_state(&m), SM_SENTRY_SAFE);
}

/* ---------------------------------------------- 穷举：不崩 + 终态合法 */
static void test_sentry_exhaustive(void)
{
    uint16_t s;
    uint16_t e;
    const sm_def_t *def = sm_sentry_def();
    sm_machine_t m;
    sm_sentry_ctx_t c;

    (void)memset(&c, 0, sizeof(c));
    c.target_valid   = true;
    c.can_shoot      = true;
    c.terrain_ok     = true;
    c.nav_ok         = true;
    c.manual_allowed = true;

    for (s = SM_SENTRY_SAFE; s <= SM_SENTRY_TELEOP; s++)
    {
        for (e = SM_EV_NONE; e <= SM_EV_CMD_AUTO; e++)
        {
            sm_init(&m, def, s, 0U);
            (void)sm_dispatch(&m, e, 100U, &c);

            /* 迁移后的状态必须是表里定义过的 */
            CHECK(sm_state_name(&m)[0] != '?');
        }
    }
}

static void test_sentry_timeout_never_lands_undefined(void)
{
    uint16_t s;
    const sm_def_t *def = sm_sentry_def();
    sm_machine_t m;
    sm_sentry_ctx_t c;

    (void)memset(&c, 0, sizeof(c));

    /* 每个状态跑到超时，终态都必须合法 */
    for (s = SM_SENTRY_SAFE; s <= SM_SENTRY_TELEOP; s++)
    {
        sm_init(&m, def, s, 0U);
        (void)sm_tick_timeout(&m, 200000U, &c);
        CHECK(sm_state_name(&m)[0] != '?');
    }
}

int main(void)
{
    printf("run: sm\n");
    test_engine_basic();
    test_engine_guard();
    test_engine_timeout();
    test_engine_force();
    test_engine_null_safe();
    test_sentry_match_flow();
    test_sentry_engage_timeout();
    test_sentry_search_timeout_to_patrol();
    test_sentry_safety_overrides_everything();
    test_sentry_manual_needs_permission();
    test_sentry_terrain();
    test_sentry_traverse_timeout_to_safe();
    test_sentry_exhaustive();
    test_sentry_timeout_never_lands_undefined();
    TEST_SUITE_REPORT("sm");
}
