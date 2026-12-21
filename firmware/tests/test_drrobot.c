/**
  ******************************************************************************
  * @file    test_drrobot.c
  * @brief   大然 PD-01-45D 驱动测试
  ******************************************************************************
  */
#include "motor_drrobot.h"
#include "can_id_map.h"
#include "test_common.h"

#include <math.h>
#include <string.h>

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

static void put_f32_le(uint8_t *p, float v)
{
    uint32_t u;
    (void)memcpy(&u, &v, sizeof(u));
    p[0] = (uint8_t)(u & 0xFFU);
    p[1] = (uint8_t)((u >> 8) & 0xFFU);
    p[2] = (uint8_t)((u >> 16) & 0xFFU);
    p[3] = (uint8_t)((u >> 24) & 0xFFU);
}

/* ------------------------------------------------------------ 构造 */

static void make_dr(motor_t *m, float dir)
{
    motor_init_defaults(m, "pitch", MOTOR_KIND_DR_PD01, CAN_BUS_MOTOR,
                        CANID_DR_PITCH_BASE, CANID_DR_PITCH_FB, 1.0f, dir);
    m->limit_min = -3.14159265f;
    m->limit_max =  3.14159265f;
}

/* ------------------------------------------------------------ 测试 */

static void test_attach_ok(void)
{
    motor_t m;

    motor_drrobot_reset();
    motor_drrobot_set_tx(fake_tx);

    make_dr(&m, 1.0f);
    CHECK(motor_drrobot_attach(&m));
    CHECK(motor_drrobot_count() == 1U);
    CHECK(m.mode == MOTOR_MODE_POSITION);
    CHECK(m.ops != NULL);
    CHECK(m.fb_id == CANID_DR_PITCH_FB);
}

static void test_attach_rejects_bad(void)
{
    motor_t m;

    motor_drrobot_reset();
    motor_drrobot_set_tx(fake_tx);

    /* 型号不支持 */
    motor_init_defaults(&m, "dm", MOTOR_KIND_DM4310, CAN_BUS_MOTOR,
                        0x001U, 0x011U, 1.0f, 1.0f);
    CHECK(!motor_drrobot_attach(&m));

    /* 不是基址（没有按 5 位对齐） */
    make_dr(&m, 1.0f);
    m.ctrl_id = CANID_DR_PITCH_BASE | 0x001U;
    CHECK(!motor_drrobot_attach(&m));

    /* 基址 0 / 越界 */
    make_dr(&m, 1.0f);
    m.ctrl_id = 0U;
    CHECK(!motor_drrobot_attach(&m));

    make_dr(&m, 1.0f);
    m.ctrl_id = (uint16_t)(64U << 5);
    CHECK(!motor_drrobot_attach(&m));

    /* 模式不对 */
    make_dr(&m, 1.0f);
    m.mode = MOTOR_MODE_VELOCITY;
    CHECK(!motor_drrobot_attach(&m));
}

static void test_attach_rejects_duplicate(void)
{
    motor_t a;
    motor_t b;

    motor_drrobot_reset();
    motor_drrobot_set_tx(fake_tx);

    make_dr(&a, 1.0f);
    CHECK(motor_drrobot_attach(&a));

    make_dr(&b, 1.0f);
    CHECK(!motor_drrobot_attach(&b));
    CHECK(motor_drrobot_count() == 1U);
}

static void test_set_angle_pack(void)
{
    motor_t m;
    const frame_t *f;

    motor_drrobot_reset();
    motor_drrobot_set_tx(fake_tx);
    frames_clear();

    make_dr(&m, 1.0f);
    CHECK(motor_drrobot_attach(&m));

    /* 90° -> 1.5708 rad */
    CHECK(motor_set(&m, 90.0f * 0.01745329252f));
    CHECK(motor_drrobot_flush() == 1U);

    f = find_frame((uint16_t)(CANID_DR_PITCH_BASE | 0x19U));
    CHECK(f != NULL);
    CHECK(f->len == 8U);
    CHECK(f->data[0] == 0x00U);
    CHECK(f->data[1] == 0x00U);
    CHECK(f->data[2] == 0xB4U);   /* 90.0f 小端 */
    CHECK(f->data[3] == 0x42U);
    CHECK(f->data[4] == 0x00U);   /* speed = 0（mode=0 不起作用） */
    CHECK(f->data[5] == 0x00U);
    CHECK(f->data[6] == 0xA8U);   /* 250.0 / 0.01 = 25000 = 0x61A8 */
    CHECK(f->data[7] == 0x61U);
}

static void test_set_angle_dir_flip(void)
{
    motor_t m;
    const frame_t *f;

    motor_drrobot_reset();
    motor_drrobot_set_tx(fake_tx);
    frames_clear();

    make_dr(&m, -1.0f);
    CHECK(motor_drrobot_attach(&m));

    CHECK(motor_set(&m, 90.0f * 0.01745329252f));
    CHECK(motor_drrobot_flush() == 1U);

    f = find_frame((uint16_t)(CANID_DR_PITCH_BASE | 0x19U));
    CHECK(f != NULL);
    CHECK(f->data[0] == 0x00U);
    CHECK(f->data[1] == 0x00U);
    CHECK(f->data[2] == 0xB4U);   /* -90.0f 小端 */
    CHECK(f->data[3] == 0xC2U);
}

static void test_flush_before_target_is_estop(void)
{
    motor_t m;
    const frame_t *f;

    motor_drrobot_reset();
    motor_drrobot_set_tx(fake_tx);
    frames_clear();

    make_dr(&m, 1.0f);
    CHECK(motor_drrobot_attach(&m));

    /* 还没下发过目标：不能发 0° 位置指令，应发急停 */
    CHECK(motor_drrobot_flush() == 1U);
    CHECK(find_frame((uint16_t)(CANID_DR_PITCH_BASE | 0x19U)) == NULL);
    f = find_frame((uint16_t)(CANID_DR_PITCH_BASE | 0x08U));
    CHECK(f != NULL);
    CHECK(f->data[0] == 0x06U);
}

static void test_mode_off_sends_estop(void)
{
    motor_t m;
    const frame_t *f;

    motor_drrobot_reset();
    motor_drrobot_set_tx(fake_tx);
    frames_clear();

    make_dr(&m, 1.0f);
    CHECK(motor_drrobot_attach(&m));

    m.mode = MOTOR_MODE_OFF;
    CHECK(motor_drrobot_flush() == 1U);

    f = find_frame((uint16_t)(CANID_DR_PITCH_BASE | 0x08U));
    CHECK(f != NULL);
    CHECK(f->len == 8U);
    CHECK(f->data[0] == 0x06U);   /* order_num = 0x06 */
    CHECK(f->data[1] == 0x00U);
    CHECK(f->data[2] == 0x00U);
    CHECK(f->data[3] == 0x00U);
    CHECK(f->data[4] == 0x00U);
    CHECK(f->data[5] == 0x00U);
    CHECK(f->data[6] == 0x00U);
    CHECK(f->data[7] == 0x00U);

    frames_clear();
    CHECK(motor_drrobot_estop(&m));
    f = find_frame((uint16_t)(CANID_DR_PITCH_BASE | 0x08U));
    CHECK(f != NULL);
    CHECK(f->data[0] == 0x06U);
}

static void test_recover_after_estop(void)
{
    motor_t m;
    const frame_t *f;

    motor_drrobot_reset();
    motor_drrobot_set_tx(fake_tx);
    frames_clear();

    make_dr(&m, 1.0f);
    CHECK(motor_drrobot_attach(&m));

    /* clear_error: 0x08 系统帧，u32 order_num=0x04 */
    CHECK(motor_drrobot_clear_error(&m));
    f = find_frame((uint16_t)(CANID_DR_PITCH_BASE | 0x08U));
    CHECK(f != NULL);
    CHECK(f->data[0] == 0x04U);
    CHECK(f->data[1] == 0U);
    CHECK(f->data[2] == 0U);
    CHECK(f->data[3] == 0U);
    CHECK(f->data[4] == 0U);

    /* set_closed_loop: CMD 0x1F，地址 30003，类型 u32=3，值 8 */
    frames_clear();
    CHECK(motor_drrobot_set_closed_loop(&m));
    f = find_frame((uint16_t)(CANID_DR_PITCH_BASE | 0x1FU));
    CHECK(f != NULL);
    CHECK(f->len == 8U);
    CHECK(f->data[0] == 0x33U);   /* 30003 = 0x7533 */
    CHECK(f->data[1] == 0x75U);
    CHECK(f->data[2] == 0x03U);
    CHECK(f->data[3] == 0x00U);
    CHECK(f->data[4] == 0x08U);
    CHECK(f->data[5] == 0x00U);
    CHECK(f->data[6] == 0x00U);
    CHECK(f->data[7] == 0x00U);

    /* recover = clear_error 后紧跟 AXIS_STATE=8，顺序不能反 */
    frames_clear();
    CHECK(motor_drrobot_recover(&m));
    CHECK(s_frame_n == 2);
    CHECK(s_frames[0].id == (uint16_t)(CANID_DR_PITCH_BASE | 0x08U));
    CHECK(s_frames[0].data[0] == 0x04U);
    CHECK(s_frames[1].id == (uint16_t)(CANID_DR_PITCH_BASE | 0x1FU));
    CHECK(s_frames[1].data[4] == 0x08U);

    /* 未 attach 的对象必须拒绝 */
    motor_t other;
    make_dr(&other, 1.0f);
    CHECK(!motor_drrobot_clear_error(&other));
    CHECK(!motor_drrobot_set_closed_loop(&other));
    CHECK(!motor_drrobot_recover(&other));
}

static void test_poll_and_feedback(void)
{
    motor_t m;
    uint8_t resp[8];
    const frame_t *f;

    motor_drrobot_reset();
    motor_drrobot_set_tx(fake_tx);
    frames_clear();

    make_dr(&m, 1.0f);
    CHECK(motor_drrobot_attach(&m));

    /* 第一次 poll：请求角度 38001 (0x9471)，响应帧 ID 0x29E */
    motor_drrobot_poll(100U);
    CHECK(s_frame_n == 1);
    f = find_frame(CANID_DR_PITCH_FB);
    CHECK(f != NULL);
    CHECK(f->data[0] == 0x71U);
    CHECK(f->data[1] == 0x94U);
    CHECK(f->data[2] == 0x00U);
    CHECK(f->data[3] == 0x00U);

    /* 回角度 90.0° */
    (void)memset(resp, 0, sizeof(resp));
    put_f32_le(&resp[4], 90.0f);
    m.ops->on_feedback(&m, resp, 8U, 100U);
    CHECK(fabsf(m.state.pos_rad - 1.5707964f) < 1e-4f);
    CHECK(m.state.angle_init);
    CHECK(m.state.rx_err == 0U);

    /* 第二次 poll：请求转速 38002 (0x9472) */
    frames_clear();
    motor_drrobot_poll(112U);
    f = find_frame(CANID_DR_PITCH_FB);
    CHECK(f != NULL);
    CHECK(f->data[0] == 0x72U);
    CHECK(f->data[1] == 0x94U);

    /* 回转速 60 r/min -> 2*pi rad/s */
    (void)memset(resp, 0, sizeof(resp));
    put_f32_le(&resp[4], 60.0f);
    m.ops->on_feedback(&m, resp, 8U, 112U);
    CHECK(fabsf(m.state.vel_rad_s - 6.2831855f) < 1e-4f);

    /* 第三次 poll：请求力矩 38003 (0x9473) */
    frames_clear();
    motor_drrobot_poll(124U);
    f = find_frame(CANID_DR_PITCH_FB);
    CHECK(f != NULL);
    CHECK(f->data[0] == 0x73U);
    CHECK(f->data[1] == 0x94U);

    (void)memset(resp, 0, sizeof(resp));
    put_f32_le(&resp[4], 1.5f);
    m.ops->on_feedback(&m, resp, 8U, 124U);
    CHECK(fabsf(m.state.torque_nm - 1.5f) < 1e-4f);

    /* 第四次 poll：请求电机温度 37002 (0x908A) */
    frames_clear();
    motor_drrobot_poll(136U);
    f = find_frame(CANID_DR_PITCH_FB);
    CHECK(f != NULL);
    CHECK(f->data[0] == 0x8AU);
    CHECK(f->data[1] == 0x90U);

    (void)memset(resp, 0, sizeof(resp));
    put_f32_le(&resp[4], 40.0f);
    m.ops->on_feedback(&m, resp, 8U, 136U);
    CHECK(fabsf(m.state.temp_c - 40.0f) < 1e-3f);

    /* 第五次 poll：请求驱动板温度 36002 (0x8CA2) */
    frames_clear();
    motor_drrobot_poll(148U);
    f = find_frame(CANID_DR_PITCH_FB);
    CHECK(f != NULL);
    CHECK(f->data[0] == 0xA2U);
    CHECK(f->data[1] == 0x8CU);

    (void)memset(resp, 0, sizeof(resp));
    put_f32_le(&resp[4], 50.0f);
    m.ops->on_feedback(&m, resp, 8U, 148U);
    CHECK(fabsf(m.state.temp_c - 50.0f) < 1e-3f);   /* 取较大值 */

    /* 第六次 poll：回到角度 38001 */
    frames_clear();
    motor_drrobot_poll(160U);
    f = find_frame(CANID_DR_PITCH_FB);
    CHECK(f != NULL);
    CHECK(f->data[0] == 0x71U);
    CHECK(f->data[1] == 0x94U);
}

static void test_feedback_echo_addr(void)
{
    motor_t m;
    uint8_t resp[8];

    motor_drrobot_reset();
    motor_drrobot_set_tx(fake_tx);

    make_dr(&m, 1.0f);
    CHECK(motor_drrobot_attach(&m));

    motor_drrobot_poll(100U);

    /* 回显参数键码 0x9471、类型 0 */
    (void)memset(resp, 0, sizeof(resp));
    resp[0] = 0x71U;
    resp[1] = 0x94U;
    put_f32_le(&resp[4], 45.0f);

    m.ops->on_feedback(&m, resp, 8U, 100U);
    CHECK(m.state.rx_err == 0U);
    CHECK(fabsf(m.state.pos_rad - 0.7853982f) < 1e-4f);
}

static void test_feedback_dir_flip(void)
{
    motor_t m;
    uint8_t resp[8];

    motor_drrobot_reset();
    motor_drrobot_set_tx(fake_tx);

    make_dr(&m, -1.0f);
    CHECK(motor_drrobot_attach(&m));

    motor_drrobot_poll(100U);
    (void)memset(resp, 0, sizeof(resp));
    put_f32_le(&resp[4], 90.0f);
    m.ops->on_feedback(&m, resp, 8U, 100U);
    CHECK(m.state.pos_rad < 0.0f);
    CHECK(fabsf(m.state.pos_rad + 1.5707964f) < 1e-4f);
}

static void test_pending_timeout(void)
{
    motor_t m;
    const frame_t *f;

    motor_drrobot_reset();
    motor_drrobot_set_tx(fake_tx);
    frames_clear();

    make_dr(&m, 1.0f);
    CHECK(motor_drrobot_attach(&m));

    motor_drrobot_poll(100U);
    frames_clear();

    /* 100 ms 内没有回应 -> 超时，重新发下一参数 */
    motor_drrobot_poll(200U);
    CHECK(s_frame_n == 1);
    f = find_frame(CANID_DR_PITCH_FB);
    CHECK(f != NULL);
    CHECK(f->data[0] == 0x72U);   /* 已推进到 38002 */
    CHECK(f->data[1] == 0x94U);
}

static void test_feedback_bad_len(void)
{
    motor_t m;
    uint8_t resp[8] = { 0 };

    motor_drrobot_reset();
    motor_drrobot_set_tx(fake_tx);

    make_dr(&m, 1.0f);
    CHECK(motor_drrobot_attach(&m));
    motor_drrobot_poll(100U);

    m.ops->on_feedback(&m, resp, 7U, 100U);
    CHECK(m.state.rx_err == 1U);
}

static void test_flush_without_tx(void)
{
    motor_t m;

    motor_drrobot_reset();
    motor_drrobot_set_tx(NULL);

    make_dr(&m, 1.0f);
    CHECK(motor_drrobot_attach(&m));
    CHECK(motor_drrobot_flush() == 0U);
}

int main(void)
{
    printf("run: drrobot\n");
    test_attach_ok();
    test_attach_rejects_bad();
    test_attach_rejects_duplicate();
    test_set_angle_pack();
    test_set_angle_dir_flip();
    test_flush_before_target_is_estop();
    test_mode_off_sends_estop();
    test_recover_after_estop();
    test_poll_and_feedback();
    test_feedback_echo_addr();
    test_feedback_dir_flip();
    test_pending_timeout();
    test_feedback_bad_len();
    test_flush_without_tx();
    TEST_SUITE_REPORT("drrobot");
}
