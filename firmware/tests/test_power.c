/**
  ******************************************************************************
  * @file    test_power.c
  * @brief   功率模型单元测试
  *
  * @note    最硬的验证是「正反算」：给定电流算功率，再反解电流，必须还原原值。
  *          这同时证明了公式和求根都没错。
  ******************************************************************************
  */
#include "power_model.h"
#include "test_common.h"

#include <math.h>

#define CHECK_CLOSE(a, b, eps)  CHECK(fabsf((float)(a) - (float)(b)) <= (eps))

static void test_empty_power(void)
{
    /* 电流转速都为 0 时只剩空载损耗 */
    CHECK_CLOSE(power_model_power(&POWER_MODEL_LEGACY, 0.0f, 0.0f), 4.081f, 1e-4f);
}

static void test_power_monotonic_in_current(void)
{
    float p1 = power_model_power(&POWER_MODEL_LEGACY, 1000.0f, 3000.0f);
    float p2 = power_model_power(&POWER_MODEL_LEGACY, 2000.0f, 3000.0f);
    float p3 = power_model_power(&POWER_MODEL_LEGACY, 4000.0f, 3000.0f);

    CHECK(p1 > 0.0f);
    CHECK(p2 > p1);
    CHECK(p3 > p2);
}

static void test_power_monotonic_in_rpm(void)
{
    float p1 = power_model_power(&POWER_MODEL_LEGACY, 2000.0f, 1000.0f);
    float p2 = power_model_power(&POWER_MODEL_LEGACY, 2000.0f, 3000.0f);
    float p3 = power_model_power(&POWER_MODEL_LEGACY, 2000.0f, 6000.0f);

    CHECK(p2 > p1);
    CHECK(p3 > p2);
}

static void test_roundtrip_current(void)
{
    static const float cur[] = { 500.0f, 1500.0f, 3000.0f, 6000.0f, 10000.0f };
    static const float rpm[] = { 1000.0f, 3000.0f, 5000.0f, 8000.0f };
    uint32_t i;
    uint32_t j;

    for (i = 0U; i < (sizeof(cur) / sizeof(cur[0])); i++)
    {
        for (j = 0U; j < (sizeof(rpm) / sizeof(rpm[0])); j++)
        {
            float power = power_model_power(&POWER_MODEL_LEGACY, cur[i], rpm[j]);
            float back  = 0.0f;

            CHECK(power > 0.0f);
            CHECK(power_model_current(&POWER_MODEL_LEGACY, rpm[j], power, true, &back));

            /* 反解电流应还原原值（允许 0.5% 数值误差） */
            CHECK_CLOSE(back, cur[i], fabsf(cur[i]) * 0.005f + 1.0f);
        }
    }
}

static void test_current_infeasible(void)
{
    float cur = 0.0f;

    /* 目标功率比空载还低 -> 该转速下不可达 */
    CHECK(!power_model_current(&POWER_MODEL_LEGACY, 3000.0f, 0.5f, true, &cur));

    /* 非法输入 */
    CHECK(!power_model_current(NULL, 3000.0f, 100.0f, true, &cur));
    CHECK(!power_model_current(&POWER_MODEL_LEGACY, 3000.0f, 100.0f, true, NULL));
    CHECK(!power_model_current(&POWER_MODEL_LEGACY, NAN, 100.0f, true, &cur));
}

static void test_limit_under_budget_is_noop(void)
{
    float currents[4] = { 200.0f, 200.0f, 200.0f, 200.0f };
    float currents_copy[4];
    float rpms[4] = { 1000.0f, 1000.0f, 1000.0f, 1000.0f };
    float scale;
    uint32_t i;

    for (i = 0U; i < 4U; i++)
    {
        currents_copy[i] = currents[i];
    }

    /* 预算给得很大，不应改动电流 */
    scale = power_model_limit(&POWER_MODEL_LEGACY, currents, rpms, 4U, 1000.0f);
    CHECK_CLOSE(scale, 1.0f, 1e-6f);

    for (i = 0U; i < 4U; i++)
    {
        CHECK_CLOSE(currents[i], currents_copy[i], 1e-6f);
    }
}

static void test_limit_over_budget_scales_down(void)
{
    float currents[4] = { 3000.0f, 3000.0f, 3000.0f, 3000.0f };
    float rpms[4]     = { 3000.0f, 3000.0f, 3000.0f, 3000.0f };
    float budget = 60.0f;
    float scale;
    float total = 0.0f;
    uint32_t i;

    scale = power_model_limit(&POWER_MODEL_LEGACY, currents, rpms, 4U, budget);

    CHECK(scale > 0.0f);
    CHECK(scale < 1.0f);

    /* 限幅后总功率应落在预算内（留 2% 数值余量） */
    for (i = 0U; i < 4U; i++)
    {
        float p = power_model_power(&POWER_MODEL_LEGACY, currents[i], rpms[i]);

        CHECK(p >= 0.0f);
        total += p;
    }

    CHECK(total <= budget * 1.02f);
    CHECK(total > budget * 0.9f);      /* 也要真的用满，不能过度保守 */
}

static void test_limit_keeps_direction(void)
{
    /* 正电流限幅后必须还是正的，不能因为求根选错分支变成负 */
    float currents[1] = { 5000.0f };
    float rpms[1]     = { 3000.0f };

    (void)power_model_limit(&POWER_MODEL_LEGACY, currents, rpms, 1U, 20.0f);

    CHECK(currents[0] > 0.0f);
    CHECK(currents[0] < 5000.0f);
}

static void test_limit_null_safe(void)
{
    float currents[1] = { 100.0f };
    float rpms[1]     = { 100.0f };

    CHECK_CLOSE(power_model_limit(NULL, currents, rpms, 1U, 50.0f), 1.0f, 1e-6f);
    CHECK_CLOSE(power_model_limit(&POWER_MODEL_LEGACY, NULL, rpms, 1U, 50.0f), 1.0f, 1e-6f);
    CHECK_CLOSE(power_model_limit(&POWER_MODEL_LEGACY, currents, rpms, 0U, 50.0f), 1.0f, 1e-6f);
    CHECK_CLOSE(power_model_limit(&POWER_MODEL_LEGACY, currents, rpms, 1U, 0.0f), 1.0f, 1e-6f);
}

int main(void)
{
    printf("run: power\n");
    test_empty_power();
    test_power_monotonic_in_current();
    test_power_monotonic_in_rpm();
    test_roundtrip_current();
    test_current_infeasible();
    test_limit_under_budget_is_noop();
    test_limit_over_budget_scales_down();
    test_limit_keeps_direction();
    test_limit_null_safe();
    TEST_SUITE_REPORT("power");
}
