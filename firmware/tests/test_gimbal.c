/**
  ******************************************************************************
  * @file    test_gimbal.c
  * @brief   双 YAW 分配 + 弹道解算 单元测试
  *
  * @note    双 YAW 用**随机扫描**验证不变式：
  *          「只要判为可达，就一定同时满足两个关节的限位，且合成角等于目标」。
  *          弹道用**反向仿真**验证：拿解出的角度跑一遍运动学，看落点对不对。
  ******************************************************************************
  */
#include "dual_yaw.h"
#include "ballistics.h"
#include "test_common.h"

#include <math.h>

#define CHECK_CLOSE(a, b, eps)  CHECK(fabsf((float)(a) - (float)(b)) <= (eps))

/* ------------------------------------------------------------ 双 YAW */

static dual_yaw_cfg_t yaw_cfg(void)
{
    dual_yaw_cfg_t c;

    c.big_min_deg   = -180.0f;
    c.big_max_deg   =  180.0f;
    c.small_min_deg =  -45.0f;
    c.small_max_deg =   45.0f;
    c.big_cutoff_hz =    2.0f;
    c.dt_s          =    0.001f;

    return c;
}

static void test_yaw_static_target(void)
{
    dual_yaw_t y;
    dual_yaw_cfg_t c = yaw_cfg();
    float big = 0.0f;
    float small = 0.0f;

    CHECK(dual_yaw_init(&y, &c));

    /* 首拍：大 YAW 直接对齐 */
    CHECK(dual_yaw_update(&y, 20.0f, 0.0f, 0.0f, &big, &small));
    CHECK_CLOSE(big, 20.0f, 1e-3f);
    CHECK_CLOSE(small, 0.0f, 1e-3f);

    /* 持续同一目标：小 YAW 应回到 0 */
    CHECK(dual_yaw_update(&y, 20.0f, big, small, &big, &small));
    CHECK_CLOSE(big + small, 20.0f, 1e-3f);
}

static void test_yaw_step_is_split(void)
{
    dual_yaw_t y;
    dual_yaw_cfg_t c = yaw_cfg();
    float big = 0.0f;
    float small = 0.0f;

    CHECK(dual_yaw_init(&y, &c));

    (void)dual_yaw_update(&y, 0.0f, 0.0f, 0.0f, &big, &small);   /* primed */

    /* 阶跃到 30°：大 YAW 只走一小步（低通），小 YAW 承担大部分 */
    (void)dual_yaw_update(&y, 30.0f, big, small, &big, &small);

    CHECK(big < 30.0f);           /* 大 YAW 没跟上 */
    CHECK(big > 0.0f);            /* 但在动 */
    CHECK_CLOSE(big + small, 30.0f, 1e-3f);   /* 合成角必须等于目标 */
}

static void test_yaw_small_limit_redistributes(void)
{
    dual_yaw_t y;
    dual_yaw_cfg_t c = yaw_cfg();
    float big = 0.0f;
    float small = 0.0f;

    CHECK(dual_yaw_init(&y, &c));
    (void)dual_yaw_update(&y, 0.0f, 0.0f, 0.0f, &big, &small);

    /* 目标 100°：小 YAW 只有 ±45，必须把大头推给大 YAW */
    CHECK(dual_yaw_update(&y, 100.0f, big, small, &big, &small));

    CHECK_CLOSE(small, c.small_max_deg, 1e-3f);       /* 小 YAW 顶到上限 */
    CHECK_CLOSE(big, 100.0f - c.small_max_deg, 1e-3f);/* 剩下的给大 YAW */
    CHECK(y.redistribute_count > 0U);
}

static void test_yaw_infeasible_when_both_limited(void)
{
    dual_yaw_t y;
    dual_yaw_cfg_t c = yaw_cfg();
    float big = 0.0f;
    float small = 0.0f;

    /* 大 YAW 只有 ±50，小 YAW ±45 -> 最大可达 95 */
    c.big_min_deg = -50.0f;
    c.big_max_deg =  50.0f;

    CHECK(dual_yaw_init(&y, &c));
    (void)dual_yaw_update(&y, 0.0f, 0.0f, 0.0f, &big, &small);

    /* 目标 200° 超出能力 */
    CHECK(!dual_yaw_update(&y, 200.0f, big, small, &big, &small));

    /* 但仍要给安全输出：两个都夹在界内 */
    CHECK(big >= c.big_min_deg);
    CHECK(big <= c.big_max_deg);
    CHECK(small >= c.small_min_deg);
    CHECK(small <= c.small_max_deg);
    CHECK(y.infeasible_count > 0U);
}

static void test_yaw_zero_invalid_blocks_output(void)
{
    dual_yaw_t y;
    dual_yaw_cfg_t c = yaw_cfg();
    float big = 99.0f;
    float small = 99.0f;

    CHECK(dual_yaw_init(&y, &c));
    dual_yaw_set_big_zero_valid(&y, false);

    /* 零位不可信：不给输出，避免云台打到底 */
    CHECK(!dual_yaw_update(&y, 30.0f, 0.0f, 0.0f, &big, &small));
    CHECK_CLOSE(big, 0.0f, 1e-6f);
    CHECK_CLOSE(small, 0.0f, 1e-6f);

    /* 恢复后正常工作 */
    dual_yaw_set_big_zero_valid(&y, true);
    CHECK(dual_yaw_update(&y, 30.0f, 0.0f, 0.0f, &big, &small));
}

static void test_yaw_bad_params(void)
{
    dual_yaw_t y;
    dual_yaw_cfg_t c = yaw_cfg();

    c.big_max_deg = -200.0f;   /* 上下限反了 */
    CHECK(!dual_yaw_init(&y, &c));

    c = yaw_cfg();
    c.dt_s = 0.0f;
    CHECK(!dual_yaw_init(&y, &c));
}

/* 简单 LCG，保证随机测试可复现 */
static uint32_t g_rng = 12345U;

static float rnd_range(float lo, float hi)
{
    g_rng = (g_rng * 1103515245U) + 12345U;
    return lo + ((float)((g_rng >> 8) & 0xFFFFU) / 65535.0f) * (hi - lo);
}

static void test_yaw_random_scan(void)
{
    dual_yaw_t y;
    dual_yaw_cfg_t c = yaw_cfg();
    float big = 0.0f;
    float small = 0.0f;
    uint32_t i;

    CHECK(dual_yaw_init(&y, &c));

    (void)dual_yaw_update(&y, 0.0f, 0.0f, 0.0f, &big, &small);

    for (i = 0U; i < 20000U; i++)
    {
        float target = rnd_range(-300.0f, 300.0f);
        bool  ok;

        ok = dual_yaw_update(&y, target, 0.0f, 0.0f, &big, &small);

        /* 不变式 1：无论可达与否，两个输出都在限位内 */
        CHECK(big >= c.big_min_deg - 1e-3f);
        CHECK(big <= c.big_max_deg + 1e-3f);
        CHECK(small >= c.small_min_deg - 1e-3f);
        CHECK(small <= c.small_max_deg + 1e-3f);

        /* 不变式 2：判为可达时，合成角必须等于目标 */
        if (ok)
        {
            CHECK_CLOSE(big + small, target, 1e-2f);
        }
    }
}

/* ------------------------------------------------------------ 弹道 */

static void test_ballistics_hits_target(void)
{
    ballistics_cfg_t cfg;
    static const float dist[] = { 2.0f, 5.0f, 10.0f, 15.0f };
    static const float dh[]   = { 0.0f, 0.5f, -0.5f, 1.0f };
    uint32_t i;
    uint32_t j;

    cfg.bullet_speed_mps = 25.0f;   /* 2027 初速上限 */
    cfg.gravity          = 9.79f;

    for (i = 0U; i < (sizeof(dist) / sizeof(dist[0])); i++)
    {
        for (j = 0U; j < (sizeof(dh) / sizeof(dh[0])); j++)
        {
            float theta = 0.0f;
            float t = 0.0f;
            float x;
            float y;

            CHECK(ballistics_solve(&cfg, dist[i], dh[j], &theta, &t));

            /* 反向仿真：用解出的角度跑一遍运动学，看落点对不对 */
            x = cfg.bullet_speed_mps * cosf(theta) * t;
            y = (cfg.bullet_speed_mps * sinf(theta) * t)
              - (0.5f * cfg.gravity * t * t);

            CHECK_CLOSE(x, dist[i], 1e-2f);
            CHECK_CLOSE(y, dh[j], 1e-2f);
        }
    }
}

static void test_ballistics_level_shot_has_positive_pitch(void)
{
    ballistics_cfg_t cfg;
    float theta = 0.0f;
    float t = 0.0f;

    cfg.bullet_speed_mps = 25.0f;
    cfg.gravity          = 9.79f;

    /* 平射也要抬一点，补偿重力下坠 */
    CHECK(ballistics_solve(&cfg, 10.0f, 0.0f, &theta, &t));
    CHECK(theta > 0.0f);
    CHECK(theta < 0.2f);      /* 十米内不会抬到离谱的角度 */
}

static void test_ballistics_out_of_range(void)
{
    ballistics_cfg_t cfg;
    float theta = 0.0f;
    float t = 0.0f;

    cfg.bullet_speed_mps = 25.0f;
    cfg.gravity          = 9.79f;

    /* 理论最大射程 v²/g ≈ 63.8 m，给个远超的值 */
    CHECK(!ballistics_solve(&cfg, 200.0f, 0.0f, &theta, &t));
}

static void test_ballistics_bad_params(void)
{
    ballistics_cfg_t cfg;
    float theta = 0.0f;
    float t = 0.0f;

    cfg.bullet_speed_mps = 25.0f;
    cfg.gravity          = 9.79f;

    CHECK(!ballistics_solve(NULL, 10.0f, 0.0f, &theta, &t));
    CHECK(!ballistics_solve(&cfg, 0.0f, 0.0f, &theta, &t));
    CHECK(!ballistics_solve(&cfg, -5.0f, 0.0f, &theta, &t));
    CHECK(!ballistics_solve(&cfg, 10.0f, 0.0f, NULL, &t));
    CHECK(!ballistics_solve(&cfg, 10.0f, 0.0f, &theta, NULL));

    cfg.bullet_speed_mps = 0.0f;
    CHECK(!ballistics_solve(&cfg, 10.0f, 0.0f, &theta, &t));
}

int main(void)
{
    printf("run: gimbal\n");
    test_yaw_static_target();
    test_yaw_step_is_split();
    test_yaw_small_limit_redistributes();
    test_yaw_infeasible_when_both_limited();
    test_yaw_zero_invalid_blocks_output();
    test_yaw_bad_params();
    test_yaw_random_scan();
    test_ballistics_hits_target();
    test_ballistics_level_shot_has_positive_pitch();
    test_ballistics_out_of_range();
    test_ballistics_bad_params();
    TEST_SUITE_REPORT("gimbal");
}
