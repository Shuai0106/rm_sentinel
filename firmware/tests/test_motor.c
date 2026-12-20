/**
  ******************************************************************************
  * @file    test_motor.c
  * @brief   电机统一接口 + 注册表 单元测试
  *
  * @note    这里不测任何厂商协议，只测「框架行为」：
  *          分发对不对、重复登记会不会被拒、超时能不能发现。
  *          厂商协议由各自的驱动测试覆盖。
  ******************************************************************************
  */
#include "motor.h"
#include "motor_mgr.h"
#include "can_id_map.h"
#include "test_common.h"

#include <math.h>
#include <string.h>

/* ------------------------------------------------------------ 假驱动 */

#define FAKE_MAX_RX   8

typedef struct
{
    /* motor_t 必须是第一个成员：
     * 结构体地址 == 首成员地址，所以 (fake_motor_t *)m 是合法的向下转换。 */
    motor_t m;

    int   set_calls;
    float last_target;
    uint8_t rx_data[FAKE_MAX_RX];
    uint8_t rx_len;
    int   rx_calls;
} fake_motor_t;

static bool fake_set_output(motor_t *m, float target)
{
    fake_motor_t *f = (fake_motor_t *)m;

    f->set_calls++;
    f->last_target = target;
    return true;
}

static void fake_on_feedback(motor_t *m, const uint8_t *data, uint8_t len, uint32_t now_ms)
{
    fake_motor_t *f = (fake_motor_t *)m;
    (void)now_ms;

    if (len <= FAKE_MAX_RX)
    {
        memcpy(f->rx_data, data, len);
        f->rx_len = len;
        f->rx_calls++;
    }
    m->state.pos_rad = 1.0f;   /* 表示确实被解析过 */
}

static const motor_ops_t FAKE_OPS =
{
    .init        = NULL,
    .set_output  = fake_set_output,
    .enable      = NULL,
    .on_feedback = fake_on_feedback,
};

static void fake_init(fake_motor_t *f, const char *tag, uint8_t bus, uint16_t ctrl, uint16_t fb)
{
    memset(f, 0, sizeof(*f));
    motor_init_defaults(&f->m, tag, MOTOR_KIND_UNKNOWN, bus, ctrl, fb, 1.0f, 1.0f);
    f->m.ops = &FAKE_OPS;
}

/* ------------------------------------------------------------ 测试 */

static void test_init_defaults(void)
{
    motor_t m;

    motor_init_defaults(&m, "yaw_big", MOTOR_KIND_DM4310,
                        CAN_BUS_MOTOR, CANID_DM_YAW_BIG, CANID_DM_YAW_BIG_FB,
                        1.0f, -1.0f);

    CHECK(m.kind == MOTOR_KIND_DM4310);
    CHECK(m.can_bus == CAN_BUS_MOTOR);
    CHECK(m.fb_id == CANID_DM_YAW_BIG_FB);
    CHECK(m.dir < 0.0f);
    CHECK(!m.state.primed);
    CHECK(!m.state.online);
    CHECK(m.state.rx_count == 0U);
}

static void test_bad_config(void)
{
    motor_t m;

    /* 减速比为 0 */
    motor_init_defaults(&m, "x", MOTOR_KIND_M3508, 1U, 0x200U, 0x201U, 0.0f, 1.0f);
    CHECK(m.gear_ratio > 0.0f);      /* 被纠正成 1，不会出现除零 */

    /* 限位反了 -> motor_set 应拒绝 */
    motor_init_defaults(&m, "x", MOTOR_KIND_M3508, 1U, 0x200U, 0x201U, 19.2f, 1.0f);
    m.ops = &FAKE_OPS;
    m.limit_min = 10.0f;
    m.limit_max = -10.0f;
    CHECK(!motor_set(&m, 1.0f));

    /* 未配置 ops */
    motor_init_defaults(&m, "x", MOTOR_KIND_M3508, 1U, 0x200U, 0x201U, 19.2f, 1.0f);
    CHECK(!motor_set(&m, 1.0f));
}

static void test_set_requires_mode(void)
{
    fake_motor_t f;

    fake_init(&f, "f1", 1U, 0x200U, 0x201U);

    /* 默认 MOTOR_MODE_OFF，不允许下发 */
    CHECK(!motor_set(&f.m, 1.0f));
    CHECK(f.set_calls == 0);

    f.m.mode = MOTOR_MODE_CURRENT;
    f.m.limit_min = -10.0f;
    f.m.limit_max = 10.0f;

    CHECK(motor_set(&f.m, 3.5f));
    CHECK(f.set_calls == 1);
    CHECK(fabsf(f.last_target - 3.5f) < 1e-6f);
}

static void test_set_clamps(void)
{
    fake_motor_t f;

    fake_init(&f, "f2", 1U, 0x200U, 0x202U);
    f.m.mode      = MOTOR_MODE_CURRENT;
    f.m.limit_min = -5.0f;
    f.m.limit_max =  5.0f;

    CHECK(motor_set(&f.m, 99.0f));
    CHECK(fabsf(f.last_target - 5.0f) < 1e-6f);

    CHECK(motor_set(&f.m, -99.0f));
    CHECK(fabsf(f.last_target + 5.0f) < 1e-6f);
}

static void test_set_rejects_nan(void)
{
    fake_motor_t f;

    fake_init(&f, "f3", 1U, 0x200U, 0x203U);
    f.m.mode = MOTOR_MODE_CURRENT;

    CHECK(!motor_set(&f.m, NAN));
    CHECK(!motor_set(&f.m, INFINITY));
    CHECK(f.set_calls == 0);
}

static void test_register_and_find(void)
{
    fake_motor_t a;
    fake_motor_t b;

    motor_mgr_init();
    fake_init(&a, "a", CAN_BUS_MOTOR, 0x200U, CANID_M3508_FRIC_L_FB);
    fake_init(&b, "b", CAN_BUS_MOTOR, 0x200U, CANID_M3508_FRIC_R_FB);

    CHECK(motor_mgr_register(&a.m));
    CHECK(motor_mgr_register(&b.m));
    CHECK(motor_mgr_count() == 2U);

    CHECK(motor_mgr_find(CAN_BUS_MOTOR, CANID_M3508_FRIC_L_FB) == &a.m);
    CHECK(motor_mgr_find(CAN_BUS_MOTOR, CANID_M3508_FRIC_R_FB) == &b.m);
    CHECK(motor_mgr_find(CAN_BUS_MOTOR, 0x2FFU) == NULL);
    CHECK(motor_mgr_find(2U, CANID_M3508_FRIC_L_FB) == NULL);   /* 总线不同 */
}

static void test_register_rejects_duplicate(void)
{
    fake_motor_t a;
    fake_motor_t dup;
    fake_motor_t other_bus;

    motor_mgr_init();
    fake_init(&a, "a", CAN_BUS_MOTOR, 0x200U, 0x201U);
    CHECK(motor_mgr_register(&a.m));

    /* 同一总线同一反馈 ID：必须拒绝，否则一帧被解析两次 */
    fake_init(&dup, "dup", CAN_BUS_MOTOR, 0x200U, 0x201U);
    CHECK(!motor_mgr_register(&dup.m));
    CHECK(motor_mgr_count() == 1U);

    /* 不同总线同一 ID：允许 */
    fake_init(&other_bus, "ob", 2U, 0x200U, 0x201U);
    CHECK(motor_mgr_register(&other_bus.m));
    CHECK(motor_mgr_count() == 2U);
}

static void test_register_rejects_no_ops(void)
{
    motor_t m;

    motor_mgr_init();
    motor_init_defaults(&m, "nops", MOTOR_KIND_M3508, 1U, 0x200U, 0x201U, 1.0f, 1.0f);
    CHECK(!motor_mgr_register(&m));   /* ops 为空 */
    CHECK(motor_mgr_count() == 0U);
}

static void test_register_table_full(void)
{
    static fake_motor_t many[MOTOR_MGR_MAX + 1U];
    uint16_t i;

    motor_mgr_init();

    for (i = 0U; i <= MOTOR_MGR_MAX; i++)
    {
        fake_init(&many[i], "m", CAN_BUS_MOTOR, 0x200U, (uint16_t)(0x300U + i));
    }

    for (i = 0U; i < MOTOR_MGR_MAX; i++)
    {
        CHECK(motor_mgr_register(&many[i].m));
    }
    CHECK(!motor_mgr_register(&many[MOTOR_MGR_MAX].m));   /* 第 13 个失败 */
    CHECK(motor_mgr_count() == MOTOR_MGR_MAX);
}

static void test_dispatch(void)
{
    fake_motor_t a;
    const uint8_t payload[8] = { 1U, 2U, 3U, 4U, 5U, 6U, 7U, 8U };

    motor_mgr_init();
    fake_init(&a, "a", CAN_BUS_MOTOR, 0x200U, 0x201U);
    CHECK(motor_mgr_register(&a.m));

    CHECK(!motor_mgr_dispatch(CAN_BUS_MOTOR, 0x2FFU, payload, 8U, 100U));  /* 没人认领 */

    CHECK(motor_mgr_dispatch(CAN_BUS_MOTOR, 0x201U, payload, 8U, 100U));
    CHECK(a.rx_calls == 1);
    CHECK(a.rx_len == 8U);
    CHECK(a.rx_data[3] == 4U);
    CHECK(a.m.state.rx_count == 1U);
    CHECK(a.m.state.primed);
    CHECK(a.m.state.online);
    CHECK(a.m.state.last_rx_ms == 100U);
    CHECK(a.m.state.pos_rad > 0.9f);      /* 解析函数被调到了 */

    /* 未知 ID 不应影响已登记电机 */
    (void)motor_mgr_dispatch(CAN_BUS_MOTOR, 0x777U, payload, 8U, 110U);
    CHECK(a.m.state.rx_count == 1U);
}

static void test_dispatch_null(void)
{
    fake_motor_t a;

    motor_mgr_init();
    fake_init(&a, "a", CAN_BUS_MOTOR, 0x200U, 0x201U);
    CHECK(motor_mgr_register(&a.m));

    CHECK(!motor_mgr_dispatch(CAN_BUS_MOTOR, 0x201U, NULL, 8U, 100U));
    CHECK(a.rx_calls == 0);
}

static void test_timeout(void)
{
    fake_motor_t a;
    const uint8_t payload[8] = { 0U };

    motor_mgr_init();
    fake_init(&a, "a", CAN_BUS_MOTOR, 0x200U, 0x201U);
    a.m.timeout_ms = 50U;
    CHECK(motor_mgr_register(&a.m));

    /* 从未收到：不算掉线 */
    motor_mgr_tick(1000U);
    CHECK(!a.m.state.online);
    CHECK(!a.m.state.primed);
    CHECK(motor_mgr_offline_count() == 0U);

    /* 收到一帧：在线 */
    CHECK(motor_mgr_dispatch(CAN_BUS_MOTOR, 0x201U, payload, 8U, 1000U));
    motor_mgr_tick(1000U);
    CHECK(a.m.state.online);

    /* 刚好到边界仍算在线 */
    motor_mgr_tick(1050U);
    CHECK(a.m.state.online);
    CHECK(motor_mgr_offline_count() == 0U);

    /* 超时：掉线 */
    motor_mgr_tick(1051U);
    CHECK(!a.m.state.online);
    CHECK(motor_mgr_offline_count() == 1U);

    /* 恢复 */
    CHECK(motor_mgr_dispatch(CAN_BUS_MOTOR, 0x201U, payload, 8U, 1100U));
    motor_mgr_tick(1100U);
    CHECK(a.m.state.online);
    CHECK(motor_mgr_offline_count() == 0U);
}

static void test_timeout_wraparound(void)
{
    fake_motor_t a;
    const uint8_t payload[8] = { 0U };

    motor_mgr_init();
    fake_init(&a, "a", CAN_BUS_MOTOR, 0x200U, 0x201U);
    a.m.timeout_ms = 50U;
    CHECK(motor_mgr_register(&a.m));

    /* 在 32 位计数末端收到，之后 now_ms 回绕 */
    CHECK(motor_mgr_dispatch(CAN_BUS_MOTOR, 0x201U, payload, 8U, 0xFFFFFFF0U));

    motor_mgr_tick(0x00000010U);     /* 过去 0x20 = 32 ms，未超时 */
    CHECK(a.m.state.online);

    motor_mgr_tick(0x00000040U);     /* 过去 0x50 = 80 ms，超时 */
    CHECK(!a.m.state.online);
}

static void test_offline_count_multiple(void)
{
    fake_motor_t a;
    fake_motor_t b;
    const uint8_t payload[8] = { 0U };

    motor_mgr_init();
    fake_init(&a, "a", CAN_BUS_MOTOR, 0x200U, 0x201U);
    fake_init(&b, "b", CAN_BUS_MOTOR, 0x200U, 0x202U);
    a.m.timeout_ms = 20U;
    b.m.timeout_ms = 20U;
    CHECK(motor_mgr_register(&a.m));
    CHECK(motor_mgr_register(&b.m));

    /* 只喂 a */
    CHECK(motor_mgr_dispatch(CAN_BUS_MOTOR, 0x201U, payload, 8U, 0U));
    motor_mgr_tick(30U);

    CHECK(!a.m.state.online);
    CHECK(!b.m.state.online);
    /* b 从未收到过，不算掉线；只有 a 算 */
    CHECK(motor_mgr_offline_count() == 1U);
}

static void test_registry_reset(void)
{
    fake_motor_t a;

    motor_mgr_init();
    fake_init(&a, "a", CAN_BUS_MOTOR, 0x200U, 0x201U);
    CHECK(motor_mgr_register(&a.m));
    CHECK(motor_mgr_count() == 1U);

    motor_mgr_init();
    CHECK(motor_mgr_count() == 0U);
    CHECK(motor_mgr_find(CAN_BUS_MOTOR, 0x201U) == NULL);

    /* 复位后可以重新登记同一个对象 */
    CHECK(motor_mgr_register(&a.m));
}

static void test_reset_state(void)
{
    fake_motor_t a;
    const uint8_t payload[8] = { 0U };

    motor_mgr_init();
    fake_init(&a, "a", CAN_BUS_MOTOR, 0x200U, 0x201U);
    CHECK(motor_mgr_register(&a.m));
    CHECK(motor_mgr_dispatch(CAN_BUS_MOTOR, 0x201U, payload, 8U, 500U));
    CHECK(a.m.state.rx_count == 1U);

    motor_reset_state(&a.m);
    CHECK(a.m.state.rx_count == 0U);
    CHECK(!a.m.state.primed);
    CHECK(!a.m.state.online);
    CHECK(fabsf(a.m.state.pos_rad) < 1e-6f);
}

static void test_id_map_no_collision(void)
{
    /* 两个达妙反馈 ID 必须不同 */
    CHECK(CANID_DM_YAW_BIG_FB != CANID_DM_FOLD_FB);

    /* 达妙的反馈 ID 不能落进大疆的反馈区 */
    CHECK(CANID_DM_YAW_BIG_FB < 0x200U);
    CHECK(CANID_DM_FOLD_FB < 0x200U);

    /* 大疆两个电机反馈 ID 不同，且都在 0x201~0x204 之内 */
    CHECK(CANID_M3508_FRIC_L_FB != CANID_M3508_FRIC_R_FB);
    CHECK(CANID_M3508_FRIC_L_FB <= 0x204U);
    CHECK(CANID_M3508_FRIC_R_FB <= 0x204U);

    /* M2006 反馈在 0x201~0x204 内，且不与 M3508 重复 */
    CHECK(CANID_M2006_FEED_FB <= 0x204U);
    CHECK(CANID_M2006_FEED_FB != CANID_M3508_FRIC_L_FB);
    CHECK(CANID_M2006_FEED_FB != CANID_M3508_FRIC_R_FB);

    /* GM6020 不与 M3508 撞 */
    CHECK(CANID_GM6020_YAW_SMALL_FB > 0x204U);

    /* 大然帧 ID 区间 0x280~0x29F，不碰大疆/达妙 */
    CHECK(CANID_DR_PITCH_BASE >= 0x280U);
    CHECK(CANID_DR_PITCH_BASE <= 0x29FU);
}

int main(void)
{
    printf("run: motor\n");
    test_init_defaults();
    test_bad_config();
    test_set_requires_mode();
    test_set_clamps();
    test_set_rejects_nan();
    test_register_and_find();
    test_register_rejects_duplicate();
    test_register_rejects_no_ops();
    test_register_table_full();
    test_dispatch();
    test_dispatch_null();
    test_timeout();
    test_timeout_wraparound();
    test_offline_count_multiple();
    test_registry_reset();
    test_reset_state();
    test_id_map_no_collision();
    TEST_SUITE_REPORT("motor");
}
