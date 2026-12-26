/**
  ******************************************************************************
  * @file    test_vision.c
  * @brief   27AutoAim_ws 串口协议（17B 下发 / 13B 反馈）单元测试
  ******************************************************************************
  */
#include "vision_proto.h"
#include "test_common.h"

#include <math.h>
#include <string.h>

static uint16_t build_cmd(uint8_t *buf, float yaw, float pitch, float depth,
                          uint8_t flag)
{
    buf[0] = 0x42U;
    buf[1] = 0x21U;
    buf[2] = 0x11U;
    memcpy(&buf[3], &yaw, 4U);
    memcpy(&buf[7], &pitch, 4U);
    memcpy(&buf[11], &depth, 4U);
    buf[15] = flag;
    buf[16] = vision_checksum(buf, 16U);
    return VISION_CMD_FRAME_LEN;
}

/* 交接文档 §4 的下发零帧（非现场抓包，但字节与校验和是权威向量） */
static void test_doc_tx_zero(void)
{
    static const uint8_t raw[VISION_CMD_FRAME_LEN] = {
        0x42U, 0x21U, 0x11U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U,
        0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x74U
    };
    vision_cmd_t c;

    CHECK_EQ_HEX(vision_checksum(raw, 16U), 0x74U);
    CHECK(vision_cmd_decode(raw, VISION_CMD_FRAME_LEN, &c));
    CHECK(c.yaw_rad == 0.0f);
    CHECK(c.pitch_rad == 0.0f);
    CHECK(c.depth_m == 0.0f);
    CHECK_EQ_HEX(c.control_flag, 0x00U);
    /* depth=0 + flag=0 是“无效目标”，不能拿去当云台目标 */
    CHECK(!c.target_valid);
}

/* 交接文档 §4 的两条反馈向量 */
static void test_doc_fb_vectors(void)
{
    static const uint8_t zero[VISION_FB_FRAME_LEN] = {
        0x42U, 0x21U, 0x0DU, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U,
        0x00U, 0x00U, 0xFFU, 0x6FU
    };
    static const uint8_t sample[VISION_FB_FRAME_LEN] = {
        0x42U, 0x21U, 0x0DU, 0x00U, 0x00U, 0x40U, 0xBFU, 0x00U, 0x00U,
        0x00U, 0x3EU, 0xFFU, 0xACU
    };
    uint8_t buf[VISION_FB_FRAME_LEN];

    CHECK_EQ_HEX(vision_fb_encode(0.0f, 0.0f, buf, sizeof(buf)), 13U);
    CHECK(memcmp(buf, zero, sizeof(zero)) == 0);
    CHECK_EQ_HEX(vision_fb_encode(-0.75f, 0.125f, buf, sizeof(buf)), 13U);
    CHECK(memcmp(buf, sample, sizeof(sample)) == 0);
    CHECK_EQ_HEX(vision_checksum(sample, 12U), 0xACU);
    CHECK_EQ_HEX(buf[11], 0xFFU);
}

/* 正常下发帧：字段解析与 target_valid */
static void test_cmd_roundtrip(void)
{
    uint8_t buf[VISION_CMD_FRAME_LEN];
    vision_cmd_t c;

    (void)build_cmd(buf, 0.5f, -0.25f, 1.5f, 0x01U);
    CHECK(vision_cmd_decode(buf, sizeof(buf), &c));
    CHECK(fabsf(c.yaw_rad - 0.5f) < 1e-6f);
    CHECK(fabsf(c.pitch_rad + 0.25f) < 1e-6f);
    CHECK(fabsf(c.depth_m - 1.5f) < 1e-6f);
    CHECK_EQ_HEX(c.control_flag, 0x01U);
    CHECK(c.target_valid);

    (void)build_cmd(buf, -3.0f, 1.0f, 0.0f, 0x00U);
    CHECK(vision_cmd_decode(buf, sizeof(buf), &c));
    CHECK(fabsf(c.yaw_rad + 3.0f) < 1e-6f);
    CHECK(!c.target_valid);
}

/* target_valid 只看 controlFlag bit0 和 depth>1e-6 */
static void test_target_valid_rules(void)
{
    uint8_t buf[VISION_CMD_FRAME_LEN];
    vision_cmd_t c;

    (void)build_cmd(buf, 0.0f, 0.0f, 0.001f, 0x01U);
    CHECK(vision_cmd_decode(buf, sizeof(buf), &c) && c.target_valid);

    (void)build_cmd(buf, 0.0f, 0.0f, 1e-7f, 0x01U);
    CHECK(vision_cmd_decode(buf, sizeof(buf), &c) && !c.target_valid);

    (void)build_cmd(buf, 0.0f, 0.0f, 1e-6f, 0x01U);
    CHECK(vision_cmd_decode(buf, sizeof(buf), &c) && !c.target_valid);

    (void)build_cmd(buf, 0.0f, 0.0f, 2.0f, 0x00U);
    CHECK(vision_cmd_decode(buf, sizeof(buf), &c) && !c.target_valid);

    /* 仅 bit0 使用：其他位不改变“目标有效”判据 */
    (void)build_cmd(buf, 0.0f, 0.0f, 2.0f, 0x03U);
    CHECK(vision_cmd_decode(buf, sizeof(buf), &c) && c.target_valid);
    CHECK_EQ_HEX(c.control_flag, 0x03U);
}

/* 帧头 / 命令 / 长度 / 校验任何一项不对都必须拒绝 */
static void test_cmd_bad_frame(void)
{
    uint8_t good[VISION_CMD_FRAME_LEN];
    uint8_t buf[VISION_CMD_FRAME_LEN];
    vision_cmd_t c;

    (void)build_cmd(good, 0.1f, 0.2f, 1.0f, 0x01U);

    memcpy(buf, good, sizeof(buf));
    buf[0] = 0x41U;
    buf[16] = vision_checksum(buf, 16U);
    CHECK(!vision_cmd_decode(buf, sizeof(buf), &c));

    memcpy(buf, good, sizeof(buf));
    buf[1] = 0x22U;
    buf[16] = vision_checksum(buf, 16U);
    CHECK(!vision_cmd_decode(buf, sizeof(buf), &c));

    memcpy(buf, good, sizeof(buf));
    buf[2] = 0x12U;
    buf[16] = vision_checksum(buf, 16U);
    CHECK(!vision_cmd_decode(buf, sizeof(buf), &c));

    memcpy(buf, good, sizeof(buf));
    buf[16] ^= 0x01U;
    CHECK(!vision_cmd_decode(buf, sizeof(buf), &c));

    CHECK(!vision_cmd_decode(good, 16U, &c));
    CHECK(!vision_cmd_decode(good, 18U, &c));
    CHECK(!vision_cmd_decode(NULL, VISION_CMD_FRAME_LEN, &c));
    CHECK(!vision_cmd_decode(good, VISION_CMD_FRAME_LEN, NULL));
}

/* 非有限值、负距离：协议明确拒发/必须拒绝 */
static void test_cmd_bad_values(void)
{
    uint8_t buf[VISION_CMD_FRAME_LEN];
    vision_cmd_t c;

    (void)build_cmd(buf, NAN, 0.0f, 1.0f, 0x01U);
    CHECK(!vision_cmd_decode(buf, sizeof(buf), &c));
    (void)build_cmd(buf, 0.0f, INFINITY, 1.0f, 0x01U);
    CHECK(!vision_cmd_decode(buf, sizeof(buf), &c));
    (void)build_cmd(buf, 0.0f, 0.0f, NAN, 0x01U);
    CHECK(!vision_cmd_decode(buf, sizeof(buf), &c));
    (void)build_cmd(buf, 0.0f, 0.0f, -0.1f, 0x01U);
    CHECK(!vision_cmd_decode(buf, sizeof(buf), &c));
    (void)build_cmd(buf, 0.0f, 0.0f, -INFINITY, 0x01U);
    CHECK(!vision_cmd_decode(buf, sizeof(buf), &c));
}

static void test_checksum_and_fb_guards(void)
{
    uint8_t buf[VISION_FB_FRAME_LEN];

    CHECK_EQ_HEX(vision_checksum(NULL, 4U), 0U);
    CHECK_EQ_HEX(vision_checksum(buf, 0U), 0U);
    CHECK_EQ_HEX(vision_fb_encode(0.0f, 0.0f, NULL, 13U), 0U);
    CHECK_EQ_HEX(vision_fb_encode(0.0f, 0.0f, buf, 12U), 0U);
    CHECK_EQ_HEX(vision_fb_encode(NAN, 0.0f, buf, 13U), 0U);
    CHECK_EQ_HEX(vision_fb_encode(0.0f, INFINITY, buf, 13U), 0U);
    CHECK_EQ_HEX(vision_fb_encode(0.0f, 0.0f, buf, 13U), 13U);
}

int main(void)
{
    printf("run: vision\n");
    test_doc_tx_zero();
    test_doc_fb_vectors();
    test_cmd_roundtrip();
    test_target_valid_rules();
    test_cmd_bad_frame();
    test_cmd_bad_values();
    test_checksum_and_fb_guards();
    TEST_SUITE_REPORT("vision");
}
