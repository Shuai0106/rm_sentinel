/**
  ******************************************************************************
  * @file    test_shoot.c
  * @brief   S3 发射链纯逻辑测试（速度斜坡、电流限幅、摩擦轮就绪互锁）
  ******************************************************************************
  */
#include "shoot.h"
#include "test_common.h"

#include <math.h>
#include <string.h>

static shoot_t s;
static motor_t ml;
static motor_t mr;
static motor_t mf;

static void make_motor(motor_t *m, const char *name, motor_kind_t kind,
                       uint16_t fb_id, float gear)
{
    (void)memset(m, 0, sizeof(*m));
    motor_init_defaults(m, name, kind, 2U, 0x200U, fb_id, gear, 1.0f);
    m->mode      = MOTOR_MODE_CURRENT;
    m->limit_min = -20.0f;
    m->limit_max =  20.0f;
    m->state.primed = true;
    m->state.online = true;
    m->state.vel_rad_s = 0.0f;
}

static void setup(void)
{
    make_motor(&ml, "fric_l", MOTOR_KIND_M3508, 0x201U, 19.2032f);
    make_motor(&mr, "fric_r", MOTOR_KIND_M3508, 0x202U, 19.2032f);
    make_motor(&mf, "feed",   MOTOR_KIND_M2006, 0x203U, 36.0f);
    shoot_init(&s, &ml, &mr, &mf);
}

static bool update_n(unsigned n)
{
    bool ok = true;
    unsigned i;

    for (i = 0U; i < n; i++)
    {
        ok = shoot_update(&s) && ok;
    }
    return ok;
}

static void test_init_and_reset(void)
{
    setup();
    CHECK(s.out_fric_l_a == 0.0f);
    CHECK(s.out_fric_r_a == 0.0f);
    CHECK(s.out_feed_a == 0.0f);
    CHECK(!s.fire_request);
    CHECK(!s.feeding);
    CHECK(s.fric_target_rad_s == 0.0f);
    CHECK(s.feed_target_rad_s == 0.0f);
    CHECK(!shoot_fric_ready(&s));

    /* 设为非零目标并跑一段，再 reset 必须全清 */
    CHECK(shoot_set_fric_target(&s, 20.0f));
    CHECK(shoot_set_feed_target(&s, 1.0f));
    shoot_set_fire(&s, true);
    CHECK(update_n(100U));
    CHECK(s.fric_ramp_rad_s > 0.0f);
    shoot_reset(&s);
    CHECK(s.out_fric_l_a == 0.0f);
    CHECK(s.out_fric_r_a == 0.0f);
    CHECK(s.out_feed_a == 0.0f);
    CHECK(s.fric_target_rad_s == 0.0f);
    CHECK(s.feed_target_rad_s == 0.0f);
    CHECK(s.fric_ramp_rad_s == 0.0f);
    CHECK(!s.fire_request);
    CHECK(!s.feeding);
    CHECK(s.fric_l == &ml);
    CHECK(s.fric_r == &mr);
    CHECK(s.feed == &mf);
}

static void test_target_validation(void)
{
    setup();
    CHECK(!shoot_set_fric_target(NULL, 1.0f));
    CHECK(!shoot_set_fric_target(&s, -0.1f));
    CHECK(!shoot_set_fric_target(&s, SHOOT_FRIC_VEL_MAX_RAD_S + 0.1f));
    CHECK(!shoot_set_fric_target(&s, NAN));
    CHECK(!shoot_set_fric_target(&s, INFINITY));
    CHECK(s.fric_target_rad_s == 0.0f);   /* 拒绝后保持原目标 */
    CHECK(shoot_set_fric_target(&s, SHOOT_FRIC_VEL_MAX_RAD_S));
    CHECK(s.fric_target_rad_s == SHOOT_FRIC_VEL_MAX_RAD_S);
    CHECK(shoot_set_fric_target(&s, 0.0f));

    CHECK(!shoot_set_feed_target(NULL, 0.1f));
    CHECK(!shoot_set_feed_target(&s, -0.1f));
    CHECK(!shoot_set_feed_target(&s, SHOOT_FEED_VEL_MAX_RAD_S + 0.1f));
    CHECK(!shoot_set_feed_target(&s, NAN));
    CHECK(s.feed_target_rad_s == 0.0f);
    CHECK(shoot_set_feed_target(&s, SHOOT_FEED_VEL_MAX_RAD_S));
    CHECK(s.feed_target_rad_s == SHOOT_FEED_VEL_MAX_RAD_S);
}

static void test_ramp_and_current_limit(void)
{
    setup();
    CHECK(shoot_set_fric_target(&s, 20.0f));

    /* 第一拍不能从 0 直接跳到 20：最多变化 accel*dt = 0.01 rad/s */
    CHECK(shoot_update(&s));
    CHECK(fabsf(s.fric_ramp_rad_s - (SHOOT_FRIC_ACCEL_RAD_S2 * SHOOT_DT_S)) < 1e-5f);
    CHECK(fabsf(s.out_fric_l_a) < 0.01f);

    /* 0 -> 20 rad/s 需要 2000 拍 */
    CHECK(update_n(1999U));
    CHECK(fabsf(s.fric_ramp_rad_s - 20.0f) < 0.02f);
    CHECK(fabsf(s.fric_target_rad_s - 20.0f) < 1e-6f);

    /* 速度反馈 0，误差大：正电流被限幅在 +4A */
    CHECK(fabsf(s.out_fric_l_a - SHOOT_FRIC_CURRENT_MAX_A) < 0.001f);
    CHECK(fabsf(s.out_fric_r_a - SHOOT_FRIC_CURRENT_MAX_A) < 0.001f);

    /* 实测速度超过目标很多：负电流限幅在 -4A */
    ml.state.vel_rad_s = 100.0f;
    mr.state.vel_rad_s = 100.0f;
    CHECK(shoot_update(&s));
    CHECK(s.out_fric_l_a <= -SHOOT_FRIC_CURRENT_MAX_A + 0.001f);
    CHECK(s.out_fric_l_a >= -SHOOT_FRIC_CURRENT_MAX_A - 0.001f);
    CHECK(s.out_fric_r_a <= -SHOOT_FRIC_CURRENT_MAX_A + 0.001f);
    CHECK(s.out_fric_r_a >= -SHOOT_FRIC_CURRENT_MAX_A - 0.001f);

    /* 目标 0：斜坡向下，绝不能变成负目标 */
    CHECK(shoot_set_fric_target(&s, 0.0f));
    CHECK(update_n(2100U));
    CHECK(s.fric_ramp_rad_s >= 0.0f);
    CHECK(s.fric_ramp_rad_s < 0.02f);
}

static void test_feed_interlock_and_hysteresis(void)
{
    setup();
    CHECK(shoot_set_fric_target(&s, 20.0f));
    CHECK(update_n(2000U));               /* 斜坡到 20 */
    CHECK(shoot_set_feed_target(&s, 1.0f));
    shoot_set_fire(&s, true);

    /* 80% 门槛 = 16 rad/s；15.9 不允许拨弹 */
    ml.state.vel_rad_s = 15.9f;
    mr.state.vel_rad_s = 15.9f;
    mf.state.vel_rad_s = 0.0f;
    CHECK(shoot_update(&s));
    CHECK(!shoot_fric_ready(&s));
    CHECK(!s.feeding);
    CHECK(s.out_feed_a == 0.0f);
    CHECK(s.feed_ramp_rad_s == 0.0f);

    /* 两轮都 >=16：允许拨弹 */
    ml.state.vel_rad_s = 16.1f;
    mr.state.vel_rad_s = 16.1f;
    CHECK(shoot_update(&s));
    CHECK(shoot_fric_ready(&s));
    CHECK(s.feeding);
    CHECK(s.out_feed_a >= 0.0f);
    CHECK(s.out_feed_a <= SHOOT_FEED_CURRENT_MAX_A);

    /* 已在拨弹：保持门槛 70% = 14；13.9 停拨弹 */
    ml.state.vel_rad_s = 13.9f;
    CHECK(shoot_update(&s));
    CHECK(!shoot_fric_ready(&s));
    CHECK(!s.feeding);
    CHECK(s.out_feed_a == 0.0f);

    /* 停了以后重新按 80% 门槛判定：14.1 不够，16.1 才恢复 */
    ml.state.vel_rad_s = 14.1f;
    CHECK(shoot_update(&s));
    CHECK(!s.feeding);
    ml.state.vel_rad_s = 16.1f;
    CHECK(shoot_update(&s));
    CHECK(s.feeding);

    /* fire off：拨弹立即 0，摩擦轮仍按目标控制 */
    shoot_set_fire(&s, false);
    CHECK(shoot_update(&s));
    CHECK(!s.feeding);
    CHECK(s.out_feed_a == 0.0f);
    CHECK(s.feed_ramp_rad_s == 0.0f);
    CHECK(s.out_fric_l_a > 0.1f);

    /* 重新 fire on，就绪后恢复拨弹 */
    shoot_set_fire(&s, true);
    CHECK(shoot_update(&s));
    CHECK(s.feeding);

    /* 摩擦轮目标改 0：即使当前转速还在，也不再判就绪、不拨弹 */
    CHECK(shoot_set_fric_target(&s, 0.0f));
    CHECK(shoot_update(&s));
    CHECK(!shoot_fric_ready(&s));
    CHECK(!s.feeding);
    CHECK(s.out_feed_a == 0.0f);
}

static void test_feed_pi_and_limit(void)
{
    setup();
    CHECK(shoot_set_fric_target(&s, 20.0f));
    CHECK(update_n(2000U));
    CHECK(shoot_set_feed_target(&s, 1.0f));
    ml.state.vel_rad_s = 20.0f;
    mr.state.vel_rad_s = 20.0f;
    shoot_set_fire(&s, true);

    CHECK(shoot_update(&s));
    CHECK(s.feeding);
    CHECK(s.out_feed_a >= 0.0f);
    CHECK(s.out_feed_a <= SHOOT_FEED_CURRENT_MAX_A);

    /* 拨弹反馈为负（与目标方向相反）-> 正电流被限在 +2.5A */
    mf.state.vel_rad_s = -100.0f;
    CHECK(shoot_update(&s));
    CHECK(fabsf(s.out_feed_a - SHOOT_FEED_CURRENT_MAX_A) < 0.001f);

    /* 反馈远超目标 -> 负电流限在 -2.5A */
    mf.state.vel_rad_s = 100.0f;
    CHECK(shoot_update(&s));
    CHECK(fabsf(s.out_feed_a + SHOOT_FEED_CURRENT_MAX_A) < 0.001f);

    /* 目标 3 rad/s：斜坡 0.5*0.001，3000 拍 * 0.0005 = 1.5? 这里只验证不会超过目标 */
    mf.state.vel_rad_s = 0.0f;
    CHECK(shoot_set_feed_target(&s, SHOOT_FEED_VEL_MAX_RAD_S));
    CHECK(update_n(7000U));
    CHECK(s.feed_ramp_rad_s <= SHOOT_FEED_VEL_MAX_RAD_S + 1e-4f);
    CHECK(fabsf(s.feed_ramp_rad_s - SHOOT_FEED_VEL_MAX_RAD_S) < 0.01f);

    /* 非拨弹状态：拨弹输出必须为 0 */
    shoot_set_fire(&s, false);
    CHECK(shoot_update(&s));
    CHECK(s.out_feed_a == 0.0f);
}

static void test_invalid_inputs_and_limits(void)
{
    setup();
    ml.state.vel_rad_s = NAN;
    CHECK(!shoot_update(&s));
    CHECK(s.out_fric_l_a == 0.0f);
    CHECK(s.out_fric_r_a == 0.0f);
    CHECK(s.out_feed_a == 0.0f);
    CHECK(!s.feeding);

    setup();
    mr.state.vel_rad_s = INFINITY;
    CHECK(!shoot_update(&s));
    CHECK(s.out_fric_l_a == 0.0f);
    CHECK(s.out_fric_r_a == 0.0f);
    CHECK(s.out_feed_a == 0.0f);

    setup();
    mf.state.vel_rad_s = NAN;
    CHECK(!shoot_update(&s));
    CHECK(s.out_feed_a == 0.0f);

    /* 任一电机未绑定 -> update 返回 false 且三路输出 0 */
    shoot_init(&s, NULL, &mr, &mf);
    CHECK(!shoot_update(&s));
    CHECK(s.out_fric_l_a == 0.0f);
    CHECK(s.out_fric_r_a == 0.0f);
    CHECK(s.out_feed_a == 0.0f);
    CHECK(!shoot_update(NULL));

    /* 输出永远不超过限幅（即使长时间误差拉满） */
    setup();
    CHECK(shoot_set_fric_target(&s, 30.0f));
    CHECK(update_n(500U));
    for (unsigned i = 0U; i < 100U; i++)
    {
        (void)shoot_update(&s);
        CHECK(fabsf(s.out_fric_l_a) <= SHOOT_FRIC_CURRENT_MAX_A + 1e-4f);
        CHECK(fabsf(s.out_fric_r_a) <= SHOOT_FRIC_CURRENT_MAX_A + 1e-4f);
        CHECK(fabsf(s.out_feed_a) <= SHOOT_FEED_CURRENT_MAX_A + 1e-4f);
    }
}

int main(void)
{
    printf("run: shoot\n");
    test_init_and_reset();
    test_target_validation();
    test_ramp_and_current_limit();
    test_feed_interlock_and_hysteresis();
    test_feed_pi_and_limit();
    test_invalid_inputs_and_limits();
    TEST_SUITE_REPORT("shoot");
}
