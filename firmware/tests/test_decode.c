/**
  ******************************************************************************
  * @file    test_decode.c
  * @brief   协议解码单元测试
  *
  * @note    每个用例都用「手写字节」构造数据段，而不是用结构体回填，
  *          这样测的是「偏移量抄对了没有」，而不是「结构体和自己一致」。
  ******************************************************************************
  */
#include "decode.h"
#include "frame.h"
#include "test_common.h"

#include <math.h>
#include <string.h>

#define CHECK_NEAR(a, b)  CHECK(fabsf((float)(a) - (float)(b)) < 1e-6f)

static void put_u16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFFU);
    p[1] = (uint8_t)((v >> 8) & 0xFFU);
}

static void put_u32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v & 0xFFU);
    p[1] = (uint8_t)((v >> 8) & 0xFFU);
    p[2] = (uint8_t)((v >> 16) & 0xFFU);
    p[3] = (uint8_t)((v >> 24) & 0xFFU);
}

static void put_u64(uint8_t *p, uint64_t v)
{
    put_u32(p, (uint32_t)(v & 0xFFFFFFFFULL));
    put_u32(p + 4, (uint32_t)((v >> 32) & 0xFFFFFFFFULL));
}

static void put_f32(uint8_t *p, float f)
{
    (void)memcpy(p, &f, sizeof(f));
}

/* ------------------------------------------------------------ 0x0201 */
static void test_robot_status(void)
{
    uint8_t d[REFEREE_LEN_ROBOT_STATUS];
    referee_robot_status_t s;

    (void)memset(d, 0, sizeof(d));
    d[0] = 7U;              /* robot_id = 哨兵 */
    d[1] = 3U;              /* level */
    put_u16(&d[2], 380U);   /* current_hp */
    put_u16(&d[4], 400U);   /* maximum_hp */
    put_u16(&d[6], 30U);    /* cooling */
    put_u16(&d[8], 260U);   /* heat limit */
    put_u16(&d[10], 100U);  /* power limit */
    put_f32(&d[12], 25.0f); /* bullet speed limit */
    d[16] = 0x07U;          /* gimbal + chassis + shooter 全开 */

    CHECK(referee_decode_robot_status(d, sizeof(d), &s));
    CHECK_EQ_HEX(s.robot_id, 7U);
    CHECK_EQ_HEX(s.robot_level, 3U);
    CHECK_EQ_HEX(s.current_hp, 380U);
    CHECK_EQ_HEX(s.maximum_hp, 400U);
    CHECK_EQ_HEX(s.shooter_cooling_value, 30U);
    CHECK_EQ_HEX(s.shooter_heat_limit, 260U);
    CHECK_EQ_HEX(s.chassis_power_limit, 100U);
    CHECK_NEAR(s.bullet_speed_limit, 25.0f);
    CHECK(s.power_gimbal_on);
    CHECK(s.power_chassis_on);
    CHECK(s.power_shooter_on);

    /* 底盘断电：bit1 = 0，其余照旧 */
    d[16] = 0x05U;
    CHECK(referee_decode_robot_status(d, sizeof(d), &s));
    CHECK(!s.power_chassis_on);
    CHECK(s.power_gimbal_on);
    CHECK(s.power_shooter_on);
}

/* ------------------------------------------------------------ 0x0202 */
static void test_power_heat_ignores_reserved(void)
{
    uint8_t d[REFEREE_LEN_POWER_HEAT];
    referee_power_heat_t p;

    /* 前 8 字节是保留位，故意填垃圾，解码结果不应受影响 */
    (void)memset(d, 0xAA, sizeof(d));
    put_u16(&d[8], 42U);
    put_u16(&d[10], 137U);
    put_u16(&d[12], 0U);

    CHECK(referee_decode_power_heat(d, sizeof(d), &p));
    CHECK_EQ_HEX(p.buffer_energy, 42U);
    CHECK_EQ_HEX(p.heat_17mm, 137U);
    CHECK_EQ_HEX(p.heat_42mm, 0U);
}

/* ------------------------------------------------------------ 0x020D */
static void test_sentry_info_bitfields(void)
{
    uint8_t d[REFEREE_LEN_SENTRY_INFO];
    referee_sentry_info_t s;
    uint32_t info1;
    uint16_t info2;
    uint64_t info3;

    /* 按协议逐位拼装 */
    info1 = (uint32_t)(1234U)                 /* bit 0-10  已兑换弹量 */
          | ((uint32_t)5U  << 11)             /* bit 11-14 远程兑换弹量次数 */
          | ((uint32_t)7U  << 15)             /* bit 15-18 远程兑换血量次数 */
          | ((uint32_t)1U  << 19)             /* bit 19    可确认免费复活 */
          | ((uint32_t)1U  << 20)             /* bit 20    可兑换立即复活 */
          | ((uint32_t)300U << 21);           /* bit 21-30 立即复活价格 */

    info2 = (uint16_t)(1U)                    /* bit 0     脱战 */
          | ((uint16_t)800U << 1)             /* bit 1-11  队伍剩余可兑换 */
          | ((uint16_t)REFEREE_POSTURE_MOVE << 12) /* bit 12-13 姿态 */
          | ((uint16_t)1U << 14)              /* bit 14    能量机关可激活 */
          | ((uint16_t)1U << 15);             /* bit 15    强化姿态 */

    info3 = (uint64_t)180U                    /* 进攻弱化前剩余 */
          | ((uint64_t)175U << 8)             /* 防御 */
          | ((uint64_t)200U << 16)            /* 移动 */
          | ((uint64_t)9U   << 32)            /* 强化进攻剩余 */
          | ((uint64_t)15U  << 40)            /* 强化防御剩余 */
          | ((uint64_t)0U   << 48);           /* 强化移动剩余 */

    (void)memset(d, 0, sizeof(d));
    put_u32(&d[0], info1);
    put_u16(&d[4], info2);
    put_u64(&d[6], info3);

    CHECK(referee_decode_sentry_info(d, sizeof(d), &s));

    CHECK_EQ_HEX(s.exchanged_allowance, 1234U);
    CHECK_EQ_HEX(s.remote_allowance_count, 5U);
    CHECK_EQ_HEX(s.remote_hp_count, 7U);
    CHECK(s.can_confirm_revive);
    CHECK(s.can_buy_instant_revive);
    CHECK_EQ_HEX(s.instant_revive_cost, 300U);

    CHECK(s.out_of_combat);
    CHECK_EQ_HEX(s.team_allowance_remain, 800U);
    CHECK_EQ_HEX(s.posture, REFEREE_POSTURE_MOVE);
    CHECK(s.energy_rune_can_activate);
    CHECK(s.posture_enhanced);

    CHECK_EQ_HEX(s.attack_degrade_remain_s, 180U);
    CHECK_EQ_HEX(s.defence_degrade_remain_s, 175U);
    CHECK_EQ_HEX(s.move_degrade_remain_s, 200U);
    CHECK_EQ_HEX(s.attack_enhance_remain_s, 9U);
    CHECK_EQ_HEX(s.defence_enhance_remain_s, 15U);
    CHECK_EQ_HEX(s.move_enhance_remain_s, 0U);
}

/* ------------------------------------------------------------ 0x0003 */
static void test_robot_hp(void)
{
    uint8_t d[REFEREE_LEN_ROBOT_HP];
    referee_robot_hp_t h;

    (void)memset(d, 0, sizeof(d));
    put_u16(&d[0], 400U);    /* 重装 */
    /* 2-3 保留 */
    put_u16(&d[4], 200U);    /* 3 号 */
    put_u16(&d[6], 150U);    /* 4 号 */
    put_u16(&d[8], (uint16_t)(int16_t)(-50));   /* 伤害差为负 */
    put_u16(&d[10], 350U);   /* 哨兵 */
    put_u16(&d[12], 500U);   /* R 前哨 */
    put_u16(&d[14], 5000U);  /* 基地 */
    put_u16(&d[16], 460U);   /* B 前哨 */
    put_u16(&d[18], 5000U);  /* 敌方基地 */
    put_u16(&d[20], 12U);    /* 己方控制度 */
    put_u16(&d[22], 8U);     /* 对方控制度 */

    CHECK(referee_decode_robot_hp(d, sizeof(d), &h));
    CHECK_EQ_HEX(h.heavy_engineer_hp, 400U);
    CHECK_EQ_HEX(h.standard_3_hp, 200U);
    CHECK_EQ_HEX(h.standard_4_hp, 150U);
    CHECK_EQ_HEX(h.sentry_hp, 350U);
    CHECK(h.total_damage_diff == -50);
    CHECK_EQ_HEX(h.base_hp, 5000U);
    CHECK_EQ_HEX(h.own_control, 12U);
    CHECK_EQ_HEX(h.enemy_control, 8U);
}

/* ------------------------------------------------------------ 位置浮点 */
static void test_robot_pos_unaliased(void)
{
    uint8_t d[REFEREE_LEN_ROBOT_POS];
    referee_robot_pos_t p;

    put_f32(&d[0], 3.5f);
    put_f32(&d[4], -1.25f);
    put_f32(&d[8], 90.0f);

    CHECK(referee_decode_robot_pos(d, sizeof(d), &p));
    CHECK_NEAR(p.x_m, 3.5f);
    CHECK_NEAR(p.y_m, -1.25f);
    CHECK_NEAR(p.yaw_deg, 90.0f);
}

/* -------------------------------------------------------- 长度保护 */
static void test_length_guard(void)
{
    uint8_t d[32];
    referee_robot_status_t s;

    (void)memset(d, 0, sizeof(d));

    CHECK(!referee_decode_robot_status(d, REFEREE_LEN_ROBOT_STATUS - 1U, &s));
    CHECK(!referee_decode_robot_status(NULL, REFEREE_LEN_ROBOT_STATUS, &s));
    CHECK(!referee_decode_robot_status(d, REFEREE_LEN_ROBOT_STATUS, NULL));
}

/* ------------------------------------------------ 端到端：造帧→解析→解码 */
static void test_end_to_end(void)
{
    uint8_t payload[REFEREE_LEN_ROBOT_STATUS];
    uint8_t wire[64];
    uint16_t wire_len;
    frame_parser_t parser;
    frame_t f;
    referee_robot_status_t s;

    (void)memset(payload, 0, sizeof(payload));
    payload[0] = 7U;
    payload[1] = 1U;
    put_u16(&payload[2], 400U);
    put_u16(&payload[4], 400U);
    put_u16(&payload[6], 30U);
    put_u16(&payload[8], 260U);
    put_u16(&payload[10], 100U);
    put_f32(&payload[12], 25.0f);
    payload[16] = 0x07U;

    wire_len = frame_build(wire, sizeof(wire), REFEREE_CMD_ROBOT_STATUS, 1U,
                           payload, (uint16_t)sizeof(payload));
    CHECK(wire_len > 0U);

    frame_parser_reset(&parser);
    (void)frame_parser_feed(&parser, wire, wire_len);

    CHECK(frame_parser_next(&parser, &f));
    CHECK_EQ_HEX(f.cmd_id, REFEREE_CMD_ROBOT_STATUS);
    CHECK_EQ_HEX(f.len, REFEREE_LEN_ROBOT_STATUS);

    CHECK(referee_decode_robot_status(f.data, f.len, &s));
    CHECK_EQ_HEX(s.robot_id, 7U);
    CHECK_EQ_HEX(s.current_hp, 400U);
    CHECK_NEAR(s.bullet_speed_limit, 25.0f);
    CHECK(s.power_chassis_on);
}

int main(void)
{
    printf("run: decode\n");
    test_robot_status();
    test_power_heat_ignores_reserved();
    test_sentry_info_bitfields();
    test_robot_hp();
    test_robot_pos_unaliased();
    test_length_guard();
    test_end_to_end();
    TEST_SUITE_REPORT("decode");
}
