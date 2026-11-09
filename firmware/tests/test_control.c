/**
  ******************************************************************************
  * @file    test_control.c
  * @brief   斜坡 / 一阶低通 / PID 单元测试
  ******************************************************************************
  */
#include "ramp.h"
#include "lpf.h"
#include "pid.h"
#include "test_common.h"

#include <math.h>
#include <string.h>

#define CHECK_CLOSE(a, b, eps)  CHECK(fabsf((float)(a) - (float)(b)) <= (eps))

/* ------------------------------------------------------------ 斜坡 */
static void test_ramp_limit(void)
{
    /* 上升受限 */
    CHECK_CLOSE(ramp_limit(0.0f, 10.0f, 2.0f, 3.0f), 2.0f, 1e-6f);
    /* 上升足够，直接到位 */
    CHECK_CLOSE(ramp_limit(0.0f, 10.0f, 20.0f, 3.0f), 10.0f, 1e-6f);
    /* 下降受限 */
    CHECK_CLOSE(ramp_limit(10.0f, 0.0f, 2.0f, 3.0f), 7.0f, 1e-6f);
    /* 已到位 */
    CHECK_CLOSE(ramp_limit(5.0f, 5.0f, 1.0f, 1.0f), 5.0f, 1e-6f);
    /* 步长为 0 时锁死 */
    CHECK_CLOSE(ramp_limit(1.0f, 9.0f, 0.0f, 0.0f), 1.0f, 1e-6f);
    /* 负步长按 0 处理，不反向跑 */
    CHECK_CLOSE(ramp_limit(1.0f, 9.0f, -5.0f, -5.0f), 1.0f, 1e-6f);
}

static void test_ramp_state(void)
{
    ramp_t r;

    (void)memset(&r, 0, sizeof(r));

    /* 首次直接对齐目标，不从 0 爬 */
    CHECK_CLOSE(ramp_update(&r, 50.0f, 1.0f, 1.0f), 50.0f, 1e-6f);
    /* 之后按步长走 */
    CHECK_CLOSE(ramp_update(&r, 60.0f, 1.0f, 1.0f), 51.0f, 1e-6f);

    ramp_reset(&r);
    CHECK_CLOSE(ramp_update(&r, -10.0f, 1.0f, 1.0f), -10.0f, 1e-6f);
}

/* ---------------------------------------------------------- 一阶低通 */
static void test_lpf_step(void)
{
    lpf_t f;
    int i;
    float v0;

    /* 10 Hz 截止、1 kHz 采样 -> alpha ≈ 0.05912 */
    CHECK(lpf_init(&f, 10.0f, 1000.0f));
    CHECK_CLOSE(f.alpha, 0.05912f, 1e-3f);

    /* 第一拍对齐输入 */
    CHECK_CLOSE(lpf_update(&f, 0.0f), 0.0f, 1e-6f);

    /* 第一拍阶跃：输出应等于 alpha */
    v0 = lpf_update(&f, 1.0f);
    CHECK_CLOSE(v0, f.alpha, 1e-6f);

    /* 单调上升且不越过 1 */
    for (i = 0; i < 200; i++)
    {
        float v = lpf_update(&f, 1.0f);
        CHECK(v >= v0 - 1e-6f);
        CHECK(v <= 1.0f + 1e-6f);
        v0 = v;
    }

    /* 足够久之后收敛到 1 */
    CHECK_CLOSE(v0, 1.0f, 1e-3f);
}

static void test_lpf_bad_params(void)
{
    lpf_t f;

    CHECK(!lpf_init(&f, 0.0f, 1000.0f));
    CHECK(!lpf_init(&f, 10.0f, 0.0f));
    /* 参数非法时退化为直通，不会崩 */
    CHECK_CLOSE(lpf_update(&f, 3.5f), 3.5f, 1e-6f);
}

/* ------------------------------------------------------------- PID */
static pid_cfg_t base_cfg(void)
{
    pid_cfg_t c;

    (void)memset(&c, 0, sizeof(c));
    c.dt        = 0.01f;
    c.out_min   = -1000.0f;
    c.out_max   =  1000.0f;
    return c;
}

static void test_pid_proportional(void)
{
    pid_t p;
    pid_cfg_t c = base_cfg();

    c.kp = 2.0f;
    CHECK(pid_init(&p, &c));

    CHECK_CLOSE(pid_update(&p, 10.0f, 0.0f), 20.0f, 1e-5f);
    CHECK_CLOSE(pid_update(&p, 10.0f, 5.0f), 10.0f, 1e-5f);
    CHECK_CLOSE(pid_update(&p, 10.0f, 10.0f), 0.0f, 1e-5f);
}

static void test_pid_output_clamp(void)
{
    pid_t p;
    pid_cfg_t c = base_cfg();

    c.kp = 100.0f;
    c.out_max = 50.0f;
    c.out_min = -50.0f;
    CHECK(pid_init(&p, &c));

    CHECK_CLOSE(pid_update(&p, 10.0f, 0.0f), 50.0f, 1e-5f);
    CHECK_CLOSE(pid_update(&p, -10.0f, 0.0f), -50.0f, 1e-5f);
}

static void test_pid_deadband(void)
{
    pid_t p;
    pid_cfg_t c = base_cfg();

    c.kp       = 10.0f;
    c.deadband = 0.5f;
    CHECK(pid_init(&p, &c));

    /* 误差 0.2 < 死区 0.5 -> 输出 0 */
    CHECK_CLOSE(pid_update(&p, 1.0f, 0.8f), 0.0f, 1e-6f);
    /* 误差 1.0 > 死区 -> 正常出力 */
    CHECK_CLOSE(pid_update(&p, 1.0f, 0.0f), 10.0f, 1e-5f);
}

static void test_pid_integral(void)
{
    pid_t p;
    pid_cfg_t c = base_cfg();

    c.ki = 1.0f;      /* kp/kd 为 0，只看积分 */
    CHECK(pid_init(&p, &c));

    /* 每拍积分增量 = ki*err*dt = 1*1*0.01 = 0.01 */
    CHECK_CLOSE(pid_update(&p, 1.0f, 0.0f), 0.01f, 1e-6f);

    {
        int i;
        for (i = 0; i < 99; i++)
        {
            (void)pid_update(&p, 1.0f, 0.0f);
        }
    }
    /* 100 拍后积分 ≈ 1.0 */
    CHECK_CLOSE(pid_update(&p, 1.0f, 0.0f), 1.01f, 1e-3f);
}

static void test_pid_integral_limit(void)
{
    pid_t p;
    pid_cfg_t c = base_cfg();

    c.ki             = 1.0f;
    c.integral_limit = 0.5f;
    CHECK(pid_init(&p, &c));

    {
        int i;
        for (i = 0; i < 500; i++)
        {
            (void)pid_update(&p, 1.0f, 0.0f);
        }
    }

    /* 积分被限在 0.5，输出不会无限增长 */
    CHECK_CLOSE(p.integral, 0.5f, 1e-6f);
    CHECK_CLOSE(pid_update(&p, 1.0f, 0.0f), 0.5f, 1e-6f);
}

static void test_pid_derivative_on_measurement(void)
{
    pid_t p;
    pid_cfg_t c = base_cfg();

    c.kd = 1.0f;      /* 只开微分 */
    CHECK(pid_init(&p, &c));

    (void)pid_update(&p, 0.0f, 0.0f);   /* primed */

    /* 目标阶跃但测量不变 -> 不应有微分冲击 */
    CHECK_CLOSE(pid_update(&p, 10.0f, 0.0f), 0.0f, 1e-6f);

    /* 测量变化 -> 微分项响应：-kd*(1-0)/0.01 = -100 */
    CHECK_CLOSE(pid_update(&p, 10.0f, 1.0f), -100.0f, 1e-3f);
}

static void test_pid_nan_fault(void)
{
    pid_t p;
    pid_cfg_t c = base_cfg();

    c.kp = 1.0f;
    CHECK(pid_init(&p, &c));

    CHECK(!pid_fault(&p));

    /* 测量值是 NaN -> 输出 0 且置故障 */
    CHECK_CLOSE(pid_update(&p, 1.0f, NAN), 0.0f, 1e-6f);
    CHECK(pid_fault(&p));
    CHECK_EQ_HEX(p.fault_count, 1U);

    /* 故障后仍返回 0，不会乱输出 */
    CHECK_CLOSE(pid_update(&p, 1.0f, 0.0f), 0.0f, 1e-6f);

    /* reset 清故障 */
    pid_reset(&p);
    CHECK(!pid_fault(&p));
    CHECK_CLOSE(pid_update(&p, 1.0f, 0.0f), 1.0f, 1e-5f);
}

static void test_pid_bad_cfg(void)
{
    pid_t p;
    pid_cfg_t c = base_cfg();

    c.dt = 0.0f;
    CHECK(!pid_init(&p, &c));
    CHECK_CLOSE(pid_update(&p, 1.0f, 0.0f), 0.0f, 1e-6f);

    c = base_cfg();
    c.out_max = -10.0f;
    c.out_min = 10.0f;
    CHECK(!pid_init(&p, &c));
}

int main(void)
{
    printf("run: control\n");
    test_ramp_limit();
    test_ramp_state();
    test_lpf_step();
    test_lpf_bad_params();
    test_pid_proportional();
    test_pid_output_clamp();
    test_pid_deadband();
    test_pid_integral();
    test_pid_integral_limit();
    test_pid_derivative_on_measurement();
    test_pid_nan_fault();
    test_pid_bad_cfg();
    TEST_SUITE_REPORT("control");
}
