/**
  ******************************************************************************
  * @file    test_dm.c
  * @brief   达妙 DM4310 驱动测试（MIT 模式）
  *
  * @note    用注入的假发送函数抓帧，逐字节核对打包结果。
  ******************************************************************************
  */
#include "motor_dm.h"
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

static void expect_zero_mit(const frame_t *f)
{
    static const uint8_t expect[8] =
    {
        0x7FU, 0xFFU, 0x7FU, 0xF0U, 0x00U, 0x00U, 0x07U, 0xFFU
    };
    uint8_t i;

    CHECK(f != NULL);
    CHECK(f->len == 8U);
    for (i = 0U; i < 8U; i++)
    {
        CHECK(f->data[i] == expect[i]);
    }
}

/* ------------------------------------------------------------ 构造 */

static void make_dm(motor_t *m, const char *name, uint16_t ctrl_id, uint16_t fb_id, float dir)
{
    motor_init_defaults(m, name, MOTOR_KIND_DM4310, CAN_BUS_MOTOR,
                        ctrl_id, fb_id, 1.0f, dir);
    m->limit_min = -DM4310_P_MAX_RAD;
    m->limit_max =  DM4310_P_MAX_RAD;
}

/* ------------------------------------------------------------ 测试 */

static void test_attach_ok(void)
{
    motor_t m;

    motor_dm_reset();
    motor_dm_set_tx(fake_tx);

    make_dm(&m, "big", CANID_DM_YAW_BIG, CANID_DM_YAW_BIG_FB, 1.0f);
    CHECK(motor_dm_attach(&m));
    CHECK(motor_dm_count() == 1U);
    CHECK(m.mode == MOTOR_MODE_MIT);   /* OFF 自动切到 MIT */
    CHECK(m.ops != NULL);
}

static void test_attach_rejects_bad(void)
{
    motor_t m;

    motor_dm_reset();
    motor_dm_set_tx(fake_tx);

    /* 型号不支持 */
    motor_init_defaults(&m, "dji", MOTOR_KIND_GM6020, CAN_BUS_MOTOR,
                        0x001U, 0x011U, 1.0f, 1.0f);
    CHECK(!motor_dm_attach(&m));

    /* 控制帧 ID 越界 */
    make_dm(&m, "bad_id", 0x000U, 0x011U, 1.0f);
    CHECK(!motor_dm_attach(&m));
    make_dm(&m, "bad_id2", 0x010U, 0x011U, 1.0f);
    CHECK(!motor_dm_attach(&m));

    /* 反馈 ID 非法 */
    make_dm(&m, "bad_fb", 0x001U, 0x000U, 1.0f);
    CHECK(!motor_dm_attach(&m));
    make_dm(&m, "same_id", 0x001U, 0x001U, 1.0f);
    CHECK(!motor_dm_attach(&m));

    /* 模式不是 OFF/MIT */
    make_dm(&m, "bad_mode", 0x001U, 0x011U, 1.0f);
    m.mode = MOTOR_MODE_VELOCITY;
    CHECK(!motor_dm_attach(&m));
}

static void test_attach_rejects_duplicate(void)
{
    motor_t a;
    motor_t b;
    motor_t c;

    motor_dm_reset();
    motor_dm_set_tx(fake_tx);

    make_dm(&a, "a", CANID_DM_YAW_BIG, CANID_DM_YAW_BIG_FB, 1.0f);
    CHECK(motor_dm_attach(&a));

    /* 同一总线、同一控制帧 ID */
    make_dm(&b, "b", CANID_DM_YAW_BIG, 0x012U, 1.0f);
    CHECK(!motor_dm_attach(&b));

    /* 同一总线、同一反馈 ID */
    make_dm(&c, "c", 0x002U, CANID_DM_YAW_BIG_FB, 1.0f);
    CHECK(!motor_dm_attach(&c));
    CHECK(motor_dm_count() == 1U);
}

static void test_pack_zero(void)
{
    motor_t m;
    const frame_t *f;

    motor_dm_reset();
    motor_dm_set_tx(fake_tx);
    frames_clear();

    make_dm(&m, "m", CANID_DM_YAW_BIG, CANID_DM_YAW_BIG_FB, 1.0f);
    CHECK(motor_dm_attach(&m));

    /* 未调用 motor_set_mit 时：cmd=0，所有 MIT 量为 0 */
    CHECK(motor_dm_flush() == 1U);
    f = find_frame(CANID_DM_YAW_BIG);
    expect_zero_mit(f);
}

static void test_pack_extremes(void)
{
    motor_t m;
    const frame_t *f;
    uint8_t i;

    motor_dm_reset();
    motor_dm_set_tx(fake_tx);
    frames_clear();

    make_dm(&m, "m", CANID_DM_YAW_BIG, CANID_DM_YAW_BIG_FB, 1.0f);
    CHECK(motor_dm_attach(&m));

    /* 正向最大：所有字段都到顶 -> 全 0xFF */
    CHECK(motor_set_mit(&m, DM4310_P_MAX_RAD, DM4310_V_MAX_RAD_S,
                        DM4310_KP_MAX, DM4310_KD_MAX, DM4310_T_MAX_NM));
    CHECK(motor_dm_flush() == 1U);
    f = find_frame(CANID_DM_YAW_BIG);
    CHECK(f != NULL);
    CHECK(f->len == 8U);
    for (i = 0U; i < 8U; i++)
    {
        CHECK(f->data[i] == 0xFFU);
    }

    /* 负向最大：全 0x00 */
    frames_clear();
    CHECK(motor_set_mit(&m, -DM4310_P_MAX_RAD, -DM4310_V_MAX_RAD_S,
                        0.0f, 0.0f, -DM4310_T_MAX_NM));
    CHECK(motor_dm_flush() == 1U);
    f = find_frame(CANID_DM_YAW_BIG);
    CHECK(f != NULL);
    for (i = 0U; i < 8U; i++)
    {
        CHECK(f->data[i] == 0x00U);
    }

    /* 超量程会被驱动限幅 */
    frames_clear();
    CHECK(motor_set_mit(&m, 100.0f, 100.0f, 1000.0f, 100.0f, 100.0f));
    CHECK(motor_dm_flush() == 1U);
    f = find_frame(CANID_DM_YAW_BIG);
    CHECK(f != NULL);
    for (i = 0U; i < 8U; i++)
    {
        CHECK(f->data[i] == 0xFFU);
    }
}

static void test_pmax_matches_measured_value(void)
{
    CHECK(fabsf(DM4310_P_MAX_RAD - 12.5664f) < 1e-6f);
    CHECK(fabsf(DM4310_V_MAX_RAD_S - 30.0f) < 1e-6f);
    CHECK(fabsf(DM4310_T_MAX_NM - 10.0f) < 1e-6f);
}

static void test_mit_limits_saturate(void)
{
    motor_t m;
    const frame_t *f;

    motor_dm_reset();
    motor_dm_set_tx(fake_tx);
    frames_clear();

    make_dm(&m, "m", CANID_DM_YAW_BIG, CANID_DM_YAW_BIG_FB, 1.0f);
    CHECK(motor_dm_attach(&m));

    /* 位置超出 P_MAX 由 motor_t 限位钳到 12.5664；速度 1000 由协议量程
     * 钳到 V_MAX=30；两者都必须体现在实际发出的帧里。 */
    CHECK(motor_set_mit(&m, 100.0f, 1000.0f, 0.0f, 0.0f, 0.0f));
    CHECK(m.cmd == DM4310_P_MAX_RAD);

    CHECK(motor_dm_flush() == 1U);
    f = find_frame(CANID_DM_YAW_BIG);
    CHECK(f != NULL);
    CHECK(f->len == 8U);
    CHECK(f->data[0] == 0xFFU);
    CHECK(f->data[1] == 0xFFU);
    CHECK(f->data[2] == 0xFFU);   /* v_raw 高 8 位 = 0xFF */
    CHECK(f->data[3] == 0xF0U);   /* v_raw 低 4 位 = 0xF，kp 高 4 位 = 0 */
    CHECK(f->data[4] == 0x00U);
    CHECK(f->data[5] == 0x00U);
    CHECK(f->data[6] == 0x07U);   /* kd 低 4 位 = 0，力矩零点 0x7FF 的高 4 位 = 7 */
    CHECK(f->data[7] == 0xFFU);   /* 力矩零点 0x7FF 的低 8 位 */
}

static void test_set_mit_rejects_negative_gains(void)
{
    motor_t m;

    motor_dm_reset();
    motor_dm_set_tx(fake_tx);

    make_dm(&m, "m", CANID_DM_YAW_BIG, CANID_DM_YAW_BIG_FB, 1.0f);
    CHECK(motor_dm_attach(&m));

    CHECK(!motor_set_mit(&m, 0.0f, 0.0f, -1.0f, 0.0f, 0.0f));
    CHECK(!motor_set_mit(&m, 0.0f, 0.0f, 0.0f, -1.0f, 0.0f));
}

static void test_feedback_decode(void)
{
    motor_t m;
    uint8_t data[8];

    motor_dm_reset();
    motor_dm_set_tx(fake_tx);

    make_dm(&m, "m", CANID_DM_YAW_BIG, CANID_DM_YAW_BIG_FB, 1.0f);
    CHECK(motor_dm_attach(&m));

    /* V1.1 反馈帧：data[0]=(ERR<<4)|ID = 0x11（ID1，ERR1=使能正常）
     * data[1..2]=POS 0x8000，data[3]=0x80，data[4]=0x08 -> VEL 0x800、TORQUE 0x800
     * data[5]=0x00（力矩低字节），data[6]=40（MOS），data[7]=45（线圈） */
    data[0] = 0x11U; data[1] = 0x80U; data[2] = 0x00U; data[3] = 0x80U;
    data[4] = 0x08U; data[5] = 0x00U; data[6] = 40U;   data[7] = 45U;

    m.ops->on_feedback(&m, data, 8U, 100U);

    CHECK(fabsf(m.state.pos_rad - 0.0001907f) < 1e-4f);
    CHECK(fabsf(m.state.vel_rad_s - 0.0073260f) < 1e-4f);
    CHECK(fabsf(m.state.torque_nm - 0.0024420f) < 1e-4f);
    CHECK(fabsf(m.state.temp_c - 45.0f) < 1e-3f);
    CHECK(m.state.error_code == 1U);          /* ERR=1 使能正常 */
    CHECK(m.state.raw_pos == 0x8000);
    CHECK(m.state.angle_init);
    CHECK(fabsf(m.state.current_a) < 1e-6f);
    CHECK(m.state.rx_err == 0U);

    /* ERR=0 失能也是合法状态 */
    data[0] = 0x01U;
    m.ops->on_feedback(&m, data, 8U, 105U);
    CHECK(m.state.error_code == 0U);

    /* ERR=0xA 过流：高半字节要原样解出来，不能当温度 */
    data[0] = 0xA1U;
    m.ops->on_feedback(&m, data, 8U, 110U);
    CHECK(m.state.error_code == 0x0AU);

    /* data[0] 低 4 位是 CAN_ID：发给 ID1 的帧却写 ID2，必须丢弃并计 rx_err */
    data[0] = 0x12U;
    m.ops->on_feedback(&m, data, 8U, 115U);
    CHECK(m.state.rx_err == 1U);
    CHECK(m.state.error_code == 0x0AU);       /* 未被错帧污染 */
}

static void test_feedback_decode_measured_frame(void)
{
    motor_t m;
    uint8_t data[8];

    /* S1 上板实测帧：92 6F AD 7F F7 FE 17 16（ID2，ERR9 欠压；静止、室温）
     * 期望：位置约 -1.604 rad，速度≈-0.00732 rad/s，力矩≈-0.00733 N·m，
     *       MOS 23℃、线圈 22℃。用这张真实帧防回归到旧布局。 */
    motor_dm_reset();
    motor_dm_set_tx(fake_tx);

    make_dm(&m, "fold", CANID_DM_FOLD, CANID_DM_FOLD_FB, 1.0f);
    CHECK(motor_dm_attach(&m));

    data[0] = 0x92U; data[1] = 0x6FU; data[2] = 0xADU; data[3] = 0x7FU;
    data[4] = 0xF7U; data[5] = 0xFEU; data[6] = 0x17U; data[7] = 0x16U;

    m.ops->on_feedback(&m, data, 8U, 100U);

    CHECK(m.state.rx_err == 0U);
    CHECK(m.state.error_code == 9U);          /* 欠压 */
    CHECK(m.state.raw_pos == 0x6FAD);
    CHECK(fabsf(m.state.pos_rad - (-1.60246f)) < 1e-4f);
    CHECK(fabsf(m.state.vel_rad_s - (-0.0073260f)) < 1e-4f);
    CHECK(fabsf(m.state.torque_nm - (-0.0073260f)) < 1e-4f);
    CHECK(fabsf(m.state.temp_c - 23.0f) < 1e-6f);
}

static void test_feedback_dir_flip(void)
{
    motor_t m;
    uint8_t data[8];

    motor_dm_reset();
    motor_dm_set_tx(fake_tx);

    make_dm(&m, "m", CANID_DM_YAW_BIG, CANID_DM_YAW_BIG_FB, -1.0f);
    CHECK(motor_dm_attach(&m));

    data[0] = 0x11U; data[1] = 0x80U; data[2] = 0x00U; data[3] = 0x80U;
    data[4] = 0x08U; data[5] = 0x00U; data[6] = 40U;   data[7] = 45U;

    m.ops->on_feedback(&m, data, 8U, 100U);

    CHECK(m.state.pos_rad < 0.0f);
    CHECK(m.state.vel_rad_s < 0.0f);
    CHECK(m.state.torque_nm < 0.0f);
    CHECK(fabsf(m.state.pos_rad + 0.0001907f) < 1e-4f);
}

static void test_feedback_bad_len(void)
{
    motor_t m;
    uint8_t data[8] = { 0 };

    motor_dm_reset();
    motor_dm_set_tx(fake_tx);

    make_dm(&m, "m", CANID_DM_YAW_BIG, CANID_DM_YAW_BIG_FB, 1.0f);
    CHECK(motor_dm_attach(&m));

    m.ops->on_feedback(&m, data, 7U, 0U);
    CHECK(m.state.rx_err == 1U);
    CHECK(fabsf(m.state.pos_rad) < 1e-6f);
}

static void test_enable_disable(void)
{
    motor_t m;
    const frame_t *f;
    uint8_t i;

    motor_dm_reset();
    motor_dm_set_tx(fake_tx);
    frames_clear();

    make_dm(&m, "m", CANID_DM_YAW_BIG, CANID_DM_YAW_BIG_FB, 1.0f);
    CHECK(motor_dm_attach(&m));

    CHECK(motor_dm_enable(&m, true));
    f = find_frame(CANID_DM_YAW_BIG);
    CHECK(f != NULL);
    CHECK(f->len == 8U);
    for (i = 0U; i < 7U; i++)
    {
        CHECK(f->data[i] == 0xFFU);
    }
    CHECK(f->data[7] == 0xFCU);

    frames_clear();
    CHECK(motor_enable(&m, false));   /* 走通用接口也应到达驱动 */
    f = find_frame(CANID_DM_YAW_BIG);
    CHECK(f != NULL);
    CHECK(f->data[7] == 0xFDU);
}

static void test_flush_two_motors(void)
{
    motor_t a;
    motor_t b;

    motor_dm_reset();
    motor_dm_set_tx(fake_tx);
    frames_clear();

    make_dm(&a, "big", CANID_DM_YAW_BIG, CANID_DM_YAW_BIG_FB, 1.0f);
    make_dm(&b, "fold", CANID_DM_FOLD, CANID_DM_FOLD_FB, 1.0f);
    CHECK(motor_dm_attach(&a));
    CHECK(motor_dm_attach(&b));

    CHECK(motor_set_mit(&a, 3.0f, 0.0f, 10.0f, 1.0f, 0.0f));
    CHECK(motor_set_mit(&b, -3.0f, 0.0f, 10.0f, 1.0f, 0.0f));

    CHECK(motor_dm_flush() == 2U);
    CHECK(s_frame_n == 2);
    CHECK(find_frame(CANID_DM_YAW_BIG) != NULL);
    CHECK(find_frame(CANID_DM_FOLD) != NULL);
}

static void test_mode_off_sends_zero(void)
{
    motor_t m;
    const frame_t *f;

    motor_dm_reset();
    motor_dm_set_tx(fake_tx);
    frames_clear();

    make_dm(&m, "m", CANID_DM_YAW_BIG, CANID_DM_YAW_BIG_FB, 1.0f);
    CHECK(motor_dm_attach(&m));

    CHECK(motor_set_mit(&m, 3.0f, 5.0f, 20.0f, 2.0f, 1.0f));

    /* 切到 OFF 后必须发零力矩，不能沿用上一条 */
    m.mode = MOTOR_MODE_OFF;
    CHECK(motor_dm_flush() == 1U);

    f = find_frame(CANID_DM_YAW_BIG);
    expect_zero_mit(f);
}

static void test_flush_without_tx(void)
{
    motor_t m;

    motor_dm_reset();
    motor_dm_set_tx(NULL);

    make_dm(&m, "m", CANID_DM_YAW_BIG, CANID_DM_YAW_BIG_FB, 1.0f);
    CHECK(motor_dm_attach(&m));
    CHECK(motor_dm_flush() == 0U);
}

int main(void)
{
    printf("run: dm\n");
    test_attach_ok();
    test_attach_rejects_bad();
    test_attach_rejects_duplicate();
    test_pack_zero();
    test_pack_extremes();
    test_pmax_matches_measured_value();
    test_mit_limits_saturate();
    test_set_mit_rejects_negative_gains();
    test_feedback_decode();
    test_feedback_decode_measured_frame();
    test_feedback_dir_flip();
    test_feedback_bad_len();
    test_enable_disable();
    test_flush_two_motors();
    test_mode_off_sends_zero();
    test_flush_without_tx();
    TEST_SUITE_REPORT("dm");
}
