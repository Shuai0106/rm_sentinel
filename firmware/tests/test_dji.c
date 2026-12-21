/**
  ******************************************************************************
  * @file    test_dji.c
  * @brief   大疆 M3508 / GM6020 驱动测试
  *
  * @note    用注入的假发送函数抓帧，逐字节核对打包结果，
  *          这样在 PC 上就能确认「上板前帧拼得对不对」。
  ******************************************************************************
  */
#include "motor_dji.h"
#include "can_id_map.h"
#include "test_common.h"

#include <math.h>
#include <string.h>

#define GEAR_M3508   19.2032085561f
#define TWO_PI_F     6.28318530718f

/* ------------------------------------------------------------ 抓帧 */

typedef struct
{
    uint8_t  bus;
    uint16_t id;
    uint8_t  data[8];
    uint8_t  len;
} frame_t;

#define MAX_FRAMES 8

static frame_t s_frames[MAX_FRAMES];
static int     s_frame_n = 0;

static bool fake_tx(uint8_t bus, uint16_t std_id, const uint8_t *data, uint8_t len)
{
    if (s_frame_n < MAX_FRAMES)
    {
        s_frames[s_frame_n].bus  = bus;
        s_frames[s_frame_n].id   = std_id;
        s_frames[s_frame_n].len  = len;
        for (uint8_t i = 0U; (i < len) && (i < 8U); i++)
        {
            s_frames[s_frame_n].data[i] = data[i];
        }
        s_frame_n++;
    }
    return true;
}

static void frames_clear(void)
{
    s_frame_n = 0;
}

static const frame_t *find_frame(uint16_t id)
{
    int i;
    for (i = 0; i < s_frame_n; i++)
    {
        if (s_frames[i].id == id)
        {
            return &s_frames[i];
        }
    }
    return NULL;
}

static int16_t frame_s16(const frame_t *f, uint8_t slot)
{
    /* DJI CAN 帧大端：DATA[0]=高 8 位，DATA[1]=低 8 位 */
    uint16_t v = (uint16_t)(((uint16_t)f->data[slot * 2U] << 8) |
                            (uint16_t)f->data[(slot * 2U) + 1U]);
    return (int16_t)v;
}

/* ------------------------------------------------------------ 构造 */

static void make_m3508(motor_t *m, uint16_t fb_id, uint16_t ctrl_id, float dir)
{
    motor_init_defaults(m, "m3508", MOTOR_KIND_M3508, CAN_BUS_MOTOR,
                        ctrl_id, fb_id, GEAR_M3508, dir);
    m->mode      = MOTOR_MODE_CURRENT;
    m->limit_min = -20.0f;
    m->limit_max =  20.0f;
}

static void make_gm6020(motor_t *m, uint16_t fb_id, float dir)
{
    motor_init_defaults(m, "gm6020", MOTOR_KIND_GM6020, CAN_BUS_MOTOR,
                        CANID_DJI_VOLTAGE_1_4, fb_id, 1.0f, dir);
    m->mode      = MOTOR_MODE_VOLTAGE;
    m->limit_min = -24.0f;
    m->limit_max =  24.0f;
}

/* Assistant 打开电流环开关后的 GM6020：0x1FE 电流控制，±3A */
static void make_gm6020_current(motor_t *m, uint16_t fb_id, float dir)
{
    motor_init_defaults(m, "gm6020", MOTOR_KIND_GM6020, CAN_BUS_MOTOR,
                        CANID_GM6020_CURRENT_1_4, fb_id, 1.0f, dir);
    m->mode      = MOTOR_MODE_CURRENT;
    m->limit_min = -3.0f;
    m->limit_max =  3.0f;
}

static void make_m2006(motor_t *m, uint16_t fb_id, float dir)
{
    motor_init_defaults(m, "m2006", MOTOR_KIND_M2006, CAN_BUS_MOTOR,
                        CANID_DJI_CURRENT_1_4, fb_id, 36.0f, dir);
    m->mode      = MOTOR_MODE_CURRENT;
    m->limit_min = -10.0f;
    m->limit_max =  10.0f;
}

/* ------------------------------------------------------------ 测试 */

static void test_attach_ok(void)
{
    motor_t a;
    motor_t b;

    motor_dji_reset();
    motor_dji_set_tx(fake_tx);

    make_m3508(&a, CANID_M3508_FRIC_L_FB, CANID_DJI_CURRENT_1_4, 1.0f);
    make_gm6020(&b, CANID_GM6020_YAW_SMALL_FB, 1.0f);

    CHECK(motor_dji_attach(&a));
    CHECK(motor_dji_attach(&b));
    CHECK(motor_dji_count() == 2U);
    CHECK(a.ops != NULL);
    CHECK(b.ops != NULL);
}

static void test_attach_rejects_wrong_ctrl_id(void)
{
    motor_t g;

    motor_dji_reset();
    motor_dji_set_tx(fake_tx);

    /* GM6020 抄了 M3508 的电流帧：必须拒绝，
     * 否则会把电压值当电流发出去 */
    motor_init_defaults(&g, "gm", MOTOR_KIND_GM6020, CAN_BUS_MOTOR,
                        CANID_DJI_CURRENT_1_4, CANID_GM6020_YAW_SMALL_FB, 1.0f, 1.0f);
    g.mode = MOTOR_MODE_VOLTAGE;
    CHECK(!motor_dji_attach(&g));
    CHECK(motor_dji_count() == 0U);
}

static void test_attach_rejects_bad_id(void)
{
    motor_t a;
    motor_t b;
    motor_t c;

    motor_dji_reset();
    motor_dji_set_tx(fake_tx);

    /* M3508 反馈 ID 超范围（0x209 -> id 9） */
    make_m3508(&a, 0x209U, CANID_DJI_CURRENT_5_8, 1.0f);
    CHECK(!motor_dji_attach(&a));

    /* 反馈 ID 低于 0x201 */
    make_m3508(&b, 0x200U, CANID_DJI_CURRENT_1_4, 1.0f);
    CHECK(!motor_dji_attach(&b));

    /* 型号不支持 */
    motor_init_defaults(&c, "dm", MOTOR_KIND_DM4310, CAN_BUS_MOTOR, 0x001U, 0x011U, 1.0f, 1.0f);
    CHECK(!motor_dji_attach(&c));
}

static void test_attach_rejects_duplicate_slot(void)
{
    motor_t a;
    motor_t dup;

    motor_dji_reset();
    motor_dji_set_tx(fake_tx);

    make_m3508(&a, CANID_M3508_FRIC_L_FB, CANID_DJI_CURRENT_1_4, 1.0f);
    CHECK(motor_dji_attach(&a));

    /* 同一个槽位再挂一个：必须失败 */
    make_m3508(&dup, CANID_M3508_FRIC_L_FB, CANID_DJI_CURRENT_1_4, 1.0f);
    CHECK(!motor_dji_attach(&dup));
}

static void test_encode_m3508_current(void)
{
    motor_t a;
    motor_t b;
    const frame_t *f;

    motor_dji_reset();
    motor_dji_set_tx(fake_tx);
    frames_clear();

    make_m3508(&a, CANID_M3508_FRIC_L_FB, CANID_DJI_CURRENT_1_4, 1.0f);   /* 槽位 0 */
    make_m3508(&b, CANID_M3508_FRIC_R_FB, CANID_DJI_CURRENT_1_4, 1.0f);   /* 槽位 1 */
    CHECK(motor_dji_attach(&a));
    CHECK(motor_dji_attach(&b));

    CHECK(motor_set(&a, 5.0f));    /* 5A  -> 4096 */
    CHECK(motor_set(&b, -20.0f));  /* -20A -> -16384 */

    CHECK(motor_dji_flush() == 1U);   /* 同一个 0x200 帧 */
    CHECK(s_frame_n == 1);

    f = find_frame(CANID_DJI_CURRENT_1_4);
    CHECK(f != NULL);
    CHECK(f->len == 8U);
    CHECK(frame_s16(f, 0) == 4096);
    CHECK(frame_s16(f, 1) == -16384);
    CHECK(frame_s16(f, 2) == 0);      /* 空槽位补 0 */
    CHECK(frame_s16(f, 3) == 0);
    /* 线上字节必须大端：4096=0x1000 -> 10 00；-16384=0xC000 -> C0 00 */
    CHECK(f->data[0] == 0x10U);
    CHECK(f->data[1] == 0x00U);
    CHECK(f->data[2] == 0xC0U);
    CHECK(f->data[3] == 0x00U);
}

static void test_encode_gm6020_voltage(void)
{
    motor_t g;
    const frame_t *f;

    motor_dji_reset();
    motor_dji_set_tx(fake_tx);
    frames_clear();

    make_gm6020(&g, CANID_GM6020_YAW_SMALL_FB, 1.0f);
    CHECK(motor_dji_attach(&g));

    CHECK(motor_set(&g, 12.0f));   /* 12V -> 12000（±25000 ↔ ±25V，1 LSB=1mV） */
    CHECK(motor_dji_flush() == 1U);

    f = find_frame(CANID_DJI_VOLTAGE_1_4);
    CHECK(f != NULL);
    CHECK(frame_s16(f, 0) == 12000);
    /* 12000 = 0x2EE0，线上高字节在前 */
    CHECK(f->data[0] == 0x2EU);
    CHECK(f->data[1] == 0xE0U);

    /* 电压量程到 ±25000：motor_t 限位 24V -> 24000；绕过限位直接写 cmd=30V 也只到 25000 */
    frames_clear();
    CHECK(motor_set(&g, 30.0f));
    CHECK(g.cmd == 24.0f);
    CHECK(motor_dji_flush() == 1U);
    f = find_frame(CANID_DJI_VOLTAGE_1_4);
    CHECK(f != NULL);
    CHECK(frame_s16(f, 0) == 24000);

    frames_clear();
    g.cmd = 30.0f;
    CHECK(motor_dji_flush() == 1U);
    f = find_frame(CANID_DJI_VOLTAGE_1_4);
    CHECK(f != NULL);
    CHECK(frame_s16(f, 0) == 25000);
}

static void test_encode_gm6020_current(void)
{
    motor_t m;
    const frame_t *f;

    motor_dji_reset();
    motor_dji_set_tx(fake_tx);
    frames_clear();

    make_gm6020_current(&m, CANID_GM6020_YAW_SMALL_FB, 1.0f);
    CHECK(motor_dji_attach(&m));

    CHECK(motor_set(&m, 1.5f));     /* 1.5A -> 8192 = 0x2000 */
    CHECK(motor_dji_flush() == 1U);
    f = find_frame(CANID_GM6020_CURRENT_1_4);
    CHECK(f != NULL);
    CHECK(f->len == 8U);
    CHECK(frame_s16(f, 0) == 8192);
    CHECK(f->data[0] == 0x20U);
    CHECK(f->data[1] == 0x00U);
    CHECK(find_frame(CANID_DJI_VOLTAGE_1_4) == NULL);   /* 电流模式不发电压帧 */
    CHECK(find_frame(CANID_DJI_CURRENT_1_4) == NULL);   /* 0x200 是 M3508 的，不是 GM6020 的 */

    frames_clear();
    CHECK(motor_set(&m, 10.0f));    /* 限位 3A -> 16384 = 0x4000 */
    CHECK(m.cmd == 3.0f);
    CHECK(motor_dji_flush() == 1U);
    f = find_frame(CANID_GM6020_CURRENT_1_4);
    CHECK(f != NULL);
    CHECK(frame_s16(f, 0) == 16384);
    CHECK(f->data[0] == 0x40U);
    CHECK(f->data[1] == 0x00U);

    /* dir=-1：+1.5A -> -8192 = 0xE000 */
    motor_dji_reset();
    make_gm6020_current(&m, CANID_GM6020_YAW_SMALL_FB, -1.0f);
    CHECK(motor_dji_attach(&m));
    frames_clear();
    CHECK(motor_set(&m, 1.5f));
    CHECK(motor_dji_flush() == 1U);
    f = find_frame(CANID_GM6020_CURRENT_1_4);
    CHECK(f != NULL);
    CHECK(frame_s16(f, 0) == -8192);

    /* 电流模式却配电压帧：必须拒绝（否则会把电压当电流发出去） */
    motor_dji_reset();
    make_gm6020_current(&m, CANID_GM6020_YAW_SMALL_FB, 1.0f);
    m.ctrl_id = CANID_DJI_VOLTAGE_1_4;
    CHECK(!motor_dji_attach(&m));
}

static void test_flush_two_groups(void)
{
    motor_t m1;
    motor_t g1;

    motor_dji_reset();
    motor_dji_set_tx(fake_tx);
    frames_clear();

    make_m3508(&m1, CANID_M3508_FRIC_L_FB, CANID_DJI_CURRENT_1_4, 1.0f);
    make_gm6020(&g1, CANID_GM6020_YAW_SMALL_FB, 1.0f);
    CHECK(motor_dji_attach(&m1));
    CHECK(motor_dji_attach(&g1));

    CHECK(motor_set(&m1, 3.0f));
    CHECK(motor_set(&g1, 6.0f));

    CHECK(motor_dji_flush() == 2U);   /* 0x200 与 0x1FF 各一帧 */
    CHECK(s_frame_n == 2);
    CHECK(find_frame(CANID_DJI_CURRENT_1_4) != NULL);
    CHECK(find_frame(CANID_DJI_VOLTAGE_1_4) != NULL);
}

static void test_mode_off_sends_zero(void)
{
    motor_t g;
    const frame_t *f;

    motor_dji_reset();
    motor_dji_set_tx(fake_tx);
    frames_clear();

    make_gm6020(&g, CANID_GM6020_YAW_SMALL_FB, 1.0f);
    CHECK(motor_dji_attach(&g));

    CHECK(motor_set(&g, 12.0f));

    /* 切到 OFF 后必须发 0，不能沿用上一次的目标 */
    g.mode = MOTOR_MODE_OFF;
    CHECK(motor_dji_flush() == 1U);

    f = find_frame(CANID_DJI_VOLTAGE_1_4);
    CHECK(f != NULL);
    CHECK(frame_s16(f, 0) == 0);
}

static void test_flush_selected_group(void)
{
    motor_t l;
    motor_t r;
    motor_t fd;
    motor_t g;
    motor_t stray;
    const motor_t *sel[3];
    const motor_t *sel4[4];
    const frame_t *f;

    motor_dji_reset();
    motor_dji_set_tx(fake_tx);
    frames_clear();

    make_m3508(&l, CANID_M3508_FRIC_L_FB, CANID_DJI_CURRENT_1_4, 1.0f);
    make_m3508(&r, CANID_M3508_FRIC_R_FB, CANID_DJI_CURRENT_1_4, -1.0f);
    make_m2006(&fd, CANID_M2006_FEED_FB, 1.0f);
    make_gm6020_current(&g, CANID_GM6020_YAW_SMALL_FB, 1.0f);
    CHECK(motor_dji_attach(&l));
    CHECK(motor_dji_attach(&r));
    CHECK(motor_dji_attach(&fd));
    CHECK(motor_dji_attach(&g));

    CHECK(motor_set(&l, 2.0f));
    CHECK(motor_set(&r, 1.0f));
    CHECK(motor_set(&fd, 0.5f));
    CHECK(motor_set(&g, 1.0f));

    /* 只选 S3 三个电机：只发 0x200 一帧，不发 GM6020 的 0x1FE */
    frames_clear();
    sel[0] = &l;
    sel[1] = &r;
    sel[2] = &fd;
    CHECK(motor_dji_flush_selected(sel, 3U) == 1U);
    CHECK(s_frame_n == 1);
    f = find_frame(CANID_DJI_CURRENT_1_4);
    CHECK(f != NULL);
    CHECK(find_frame(CANID_GM6020_CURRENT_1_4) == NULL);
    if (f != NULL)
    {
        CHECK(frame_s16(f, 0) == 1638);    /* 2A */
        CHECK(frame_s16(f, 1) == -819);    /* 1A，dir=-1 -> 取反 */
        CHECK(frame_s16(f, 2) == 500);     /* 0.5A */
        CHECK(frame_s16(f, 3) == 0);
    }

    /* 只选左轮：同一帧里未选中的右轮/拨弹槽位必须是 0 */
    frames_clear();
    sel[0] = &l;
    CHECK(motor_dji_flush_selected(sel, 1U) == 1U);
    CHECK(s_frame_n == 1);
    f = find_frame(CANID_DJI_CURRENT_1_4);
    CHECK(f != NULL);
    if (f != NULL)
    {
        CHECK(frame_s16(f, 0) == 1638);
        CHECK(frame_s16(f, 1) == 0);
        CHECK(frame_s16(f, 2) == 0);
        CHECK(frame_s16(f, 3) == 0);
    }

    /* 未纳管的指针必须被跳过 */
    make_m3508(&stray, 0x204U, CANID_DJI_CURRENT_1_4, 1.0f);
    frames_clear();
    sel4[0] = &l;
    sel4[1] = &r;
    sel4[2] = &fd;
    sel4[3] = &stray;
    CHECK(motor_dji_flush_selected(sel4, 4U) == 1U);
    CHECK(s_frame_n == 1);
    f = find_frame(CANID_DJI_CURRENT_1_4);
    CHECK(f != NULL);
    if (f != NULL)
    {
        CHECK(frame_s16(f, 3) == 0);
    }

    /* 原来的全量 flush 行为不变：0x200 + 0x1FE 两帧 */
    frames_clear();
    CHECK(motor_dji_flush() == 2U);
    CHECK(find_frame(CANID_DJI_CURRENT_1_4) != NULL);
    CHECK(find_frame(CANID_GM6020_CURRENT_1_4) != NULL);

    /* 参数非法返回 0 */
    CHECK(motor_dji_flush_selected(NULL, 3U) == 0U);
    CHECK(motor_dji_flush_selected(sel, 0U) == 0U);
    CHECK(motor_dji_flush_selected(sel, 9U) == 0U);
}

static void test_feedback_basic(void)
{
    motor_t m;
    uint8_t data[8];

    motor_dji_reset();
    motor_dji_set_tx(fake_tx);

    make_m3508(&m, CANID_M3508_FRIC_L_FB, CANID_DJI_CURRENT_1_4, 1.0f);
    CHECK(motor_dji_attach(&m));

    /* 首帧：只记录初值，角度归零（大端：高字节在前） */
    data[0] = 0x10; data[1] = 0x00;   /* raw = 4096 -> 180° */
    data[2] = 0x00; data[3] = 0x64;   /* rpm = 100 */
    data[4] = 0x40; data[5] = 0x00;   /* cur = 16384 -> 20A */
    data[6] = 40;   data[7] = 0;

    m.ops->on_feedback(&m, data, 8U, 100U);

    CHECK(m.state.angle_init);
    CHECK(fabsf(m.state.pos_rad) < 1e-6f);
    CHECK(m.state.raw_pos == 4096);
    CHECK(fabsf(m.state.current_a - 20.0f) < 1e-3f);
    CHECK(fabsf(m.state.temp_c - 40.0f) < 1e-3f);

    /* 转速：100 rpm 转子 -> 输出轴 rad/s */
    {
        float expect = 100.0f * TWO_PI_F / 60.0f / GEAR_M3508;
        CHECK(fabsf(m.state.vel_rad_s - expect) < 1e-4f);
    }

    /* 第二帧：raw 4096 -> 4100，正转 4 个计数 */
    data[0] = 0x10; data[1] = 0x04;
    m.ops->on_feedback(&m, data, 8U, 110U);

    {
        float expect = 4.0f * TWO_PI_F / 8192.0f / GEAR_M3508;
        CHECK(fabsf(m.state.pos_rad - expect) < 1e-6f);
    }
}

static void test_feedback_wraparound(void)
{
    motor_t m;
    uint8_t data[8];

    motor_dji_reset();
    motor_dji_set_tx(fake_tx);

    make_m3508(&m, CANID_M3508_FRIC_L_FB, CANID_DJI_CURRENT_1_4, 1.0f);
    CHECK(motor_dji_attach(&m));

    data[2] = 0; data[3] = 0; data[4] = 0; data[5] = 0; data[6] = 25; data[7] = 0;

    /* 起始 raw = 8188 = 0x1FFC（大端） */
    data[0] = (uint8_t)(8188 >> 8); data[1] = (uint8_t)(8188 & 0xFF);
    m.ops->on_feedback(&m, data, 8U, 0U);

    /* 跨过零点到 raw = 3，等价于前进 7 个计数，而不是倒退 8185 */
    data[0] = 0; data[1] = 3;
    m.ops->on_feedback(&m, data, 8U, 10U);

    {
        float expect = 7.0f * TWO_PI_F / 8192.0f / GEAR_M3508;
        CHECK(fabsf(m.state.pos_rad - expect) < 1e-6f);
    }
}

static void test_encode_dir_flip(void)
{
    motor_t m;
    const frame_t *f;

    /* M3508 dir=-1：上层的正电流必须变成负的原始电流 */
    motor_dji_reset();
    motor_dji_set_tx(fake_tx);
    frames_clear();

    make_m3508(&m, CANID_M3508_FRIC_L_FB, CANID_DJI_CURRENT_1_4, -1.0f);
    CHECK(motor_dji_attach(&m));

    CHECK(motor_set(&m, 5.0f));
    CHECK(motor_dji_flush() == 1U);
    f = find_frame(CANID_DJI_CURRENT_1_4);
    CHECK(f != NULL);
    CHECK(frame_s16(f, 0) == -4096);

    frames_clear();
    CHECK(motor_set(&m, 99.0f));        /* 限位先钳到 +20A -> 原始 -16384 */
    CHECK(m.cmd == 20.0f);
    CHECK(motor_dji_flush() == 1U);
    f = find_frame(CANID_DJI_CURRENT_1_4);
    CHECK(f != NULL);
    CHECK(frame_s16(f, 0) == -16384);

    /* GM6020 dir=-1：+12V -> -12000，超限 100 -> 先钳 24V -> -24000 */
    motor_dji_reset();
    make_gm6020(&m, CANID_GM6020_YAW_SMALL_FB, -1.0f);
    CHECK(motor_dji_attach(&m));
    frames_clear();
    CHECK(motor_set(&m, 12.0f));
    CHECK(motor_dji_flush() == 1U);
    f = find_frame(CANID_DJI_VOLTAGE_1_4);
    CHECK(f != NULL);
    CHECK(frame_s16(f, 0) == -12000);

    frames_clear();
    CHECK(motor_set(&m, 100.0f));
    CHECK(m.cmd == 24.0f);
    CHECK(motor_dji_flush() == 1U);
    f = find_frame(CANID_DJI_VOLTAGE_1_4);
    CHECK(f != NULL);
    CHECK(frame_s16(f, 0) == -24000);

    /* M2006 dir=-1：+10A -> 槽位 2 的 -10000 */
    motor_dji_reset();
    make_m2006(&m, CANID_M2006_FEED_FB, -1.0f);
    CHECK(motor_dji_attach(&m));
    frames_clear();
    CHECK(motor_set(&m, 10.0f));
    CHECK(motor_dji_flush() == 1U);
    f = find_frame(CANID_DJI_CURRENT_1_4);
    CHECK(f != NULL);
    CHECK(frame_s16(f, 2) == -10000);
}

static void test_feedback_dir_flip(void)
{
    motor_t m;
    uint8_t data[8];

    motor_dji_reset();
    motor_dji_set_tx(fake_tx);

    /* dir = -1：正转应表现为角度减小、速度变负、有符号电流也变负 */
    make_m3508(&m, CANID_M3508_FRIC_L_FB, CANID_DJI_CURRENT_1_4, -1.0f);
    CHECK(motor_dji_attach(&m));

    data[0] = 0x10; data[1] = 0x00;   /* 4096 */
    data[2] = 0x00; data[3] = 0x64;   /* rpm 100 */
    data[4] = 0x40; data[5] = 0x00;   /* 16384 -> 20A（原始方向） */
    data[6] = 30; data[7] = 0;
    m.ops->on_feedback(&m, data, 8U, 0U);

    data[0] = 0x10; data[1] = 0x04;
    m.ops->on_feedback(&m, data, 8U, 10U);

    {
        float expect = 4.0f * TWO_PI_F / 8192.0f / GEAR_M3508;
        CHECK(m.state.pos_rad < 0.0f);
        CHECK(fabsf(m.state.pos_rad + expect) < 1e-6f);
        CHECK(m.state.vel_rad_s < 0.0f);
        CHECK(fabsf(m.state.current_a + 20.0f) < 1e-3f);
    }

    /* 同样的原始电流，dir=+1 时 current_a 应为正 */
    motor_dji_reset();
    make_m3508(&m, CANID_M3508_FRIC_L_FB, CANID_DJI_CURRENT_1_4, 1.0f);
    CHECK(motor_dji_attach(&m));
    m.ops->on_feedback(&m, data, 8U, 10U);
    CHECK(fabsf(m.state.current_a - 20.0f) < 1e-3f);

    /* GM6020 分支同样乘 dir：原始 16384 -> 3A */
    motor_dji_reset();
    make_gm6020(&m, CANID_GM6020_YAW_SMALL_FB, -1.0f);
    CHECK(motor_dji_attach(&m));
    (void)memset(data, 0, sizeof(data));
    data[0] = 0x10; data[1] = 0x00;
    data[4] = 0x40; data[5] = 0x00;   /* 16384 */
    m.ops->on_feedback(&m, data, 8U, 0U);
    CHECK(fabsf(m.state.current_a + 3.0f) < 1e-3f);
}

static void test_feedback_bad_frame(void)
{
    motor_t m;
    uint8_t data[8] = { 0 };

    motor_dji_reset();
    motor_dji_set_tx(fake_tx);

    make_m3508(&m, CANID_M3508_FRIC_L_FB, CANID_DJI_CURRENT_1_4, 1.0f);
    CHECK(motor_dji_attach(&m));

    /* 长度不足 */
    m.ops->on_feedback(&m, data, 6U, 0U);
    CHECK(m.state.rx_err == 1U);

    /* 角度越界（8192 不在 0~8191；大端 0x2000） */
    data[0] = 0x20; data[1] = 0x00;
    m.ops->on_feedback(&m, data, 8U, 0U);
    CHECK(m.state.rx_err == 2U);
    CHECK(!m.state.angle_init);      /* 不可信的数据不参与累积 */
}

static void test_flush_without_tx(void)
{
    motor_t a;

    motor_dji_reset();
    motor_dji_set_tx(NULL);

    make_m3508(&a, CANID_M3508_FRIC_L_FB, CANID_DJI_CURRENT_1_4, 1.0f);
    CHECK(motor_dji_attach(&a));
    CHECK(motor_dji_flush() == 0U);
}

static void test_attach_m2006(void)
{
    motor_t m;

    motor_dji_reset();
    motor_dji_set_tx(fake_tx);

    make_m2006(&m, CANID_M2006_FEED_FB, 1.0f);
    CHECK(motor_dji_attach(&m));
    CHECK(motor_dji_count() == 1U);
}

static void test_encode_m2006_current(void)
{
    motor_t m;
    const frame_t *f;

    motor_dji_reset();
    motor_dji_set_tx(fake_tx);
    frames_clear();

    make_m2006(&m, CANID_M2006_FEED_FB, 1.0f);   /* ID 3 -> 槽位 2 */
    CHECK(motor_dji_attach(&m));

    CHECK(motor_set(&m, 10.0f));
    CHECK(motor_dji_flush() == 1U);
    f = find_frame(CANID_DJI_CURRENT_1_4);
    CHECK(f != NULL);
    CHECK(f->len == 8U);
    CHECK(frame_s16(f, 0) == 0);
    CHECK(frame_s16(f, 1) == 0);
    CHECK(frame_s16(f, 2) == 10000);
    CHECK(frame_s16(f, 3) == 0);

    frames_clear();
    CHECK(motor_set(&m, -10.0f));
    CHECK(motor_dji_flush() == 1U);
    f = find_frame(CANID_DJI_CURRENT_1_4);
    CHECK(f != NULL);
    CHECK(frame_s16(f, 2) == -10000);
}

static void test_feedback_m2006(void)
{
    motor_t m;
    uint8_t data[8];

    motor_dji_reset();
    motor_dji_set_tx(fake_tx);

    make_m2006(&m, CANID_M2006_FEED_FB, 1.0f);
    CHECK(motor_dji_attach(&m));

    /* 首帧：角度 4096，rpm 100，实际转矩电流 10000 -> 10A，data[6] 无意义（大端） */
    data[0] = 0x10; data[1] = 0x00;
    data[2] = 0x00; data[3] = 0x64;
    data[4] = 0x27; data[5] = 0x10;   /* 10000 */
    data[6] = 123U; data[7] = 0U;

    m.ops->on_feedback(&m, data, 8U, 100U);
    CHECK(m.state.angle_init);
    CHECK(fabsf(m.state.pos_rad) < 1e-6f);
    CHECK(fabsf(m.state.current_a - 10.0f) < 1e-3f);
    CHECK(fabsf(m.state.temp_c) < 1e-6f);      /* C610 无温度反馈 */

    {
        float expect = 100.0f * TWO_PI_F / 60.0f / 36.0f;
        CHECK(fabsf(m.state.vel_rad_s - expect) < 1e-4f);
    }

    /* 第二帧：前进 4 个计数，按 36:1 折算 */
    data[0] = 0x10; data[1] = 0x04;
    m.ops->on_feedback(&m, data, 8U, 110U);
    {
        float expect = 4.0f * TWO_PI_F / 8192.0f / 36.0f;
        CHECK(fabsf(m.state.pos_rad - expect) < 1e-6f);
    }
}

int main(void)
{
    printf("run: dji\n");
    test_attach_ok();
    test_attach_m2006();
    test_attach_rejects_wrong_ctrl_id();
    test_attach_rejects_bad_id();
    test_attach_rejects_duplicate_slot();
    test_encode_m3508_current();
    test_encode_m2006_current();
    test_encode_gm6020_voltage();
    test_encode_gm6020_current();
    test_flush_two_groups();
    test_flush_selected_group();
    test_mode_off_sends_zero();
    test_feedback_basic();
    test_feedback_m2006();
    test_feedback_wraparound();
    test_feedback_dir_flip();
    test_feedback_bad_frame();
    test_flush_without_tx();
    test_encode_dir_flip();
    TEST_SUITE_REPORT("dji");
}
