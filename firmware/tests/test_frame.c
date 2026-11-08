/**
  ******************************************************************************
  * @file    test_frame.c
  * @brief   帧解析器单元测试
  *
  * @note    覆盖四个「一定会踩」的坑：
  *          1. data 里含 0xA5
  *          2. CRC 错必须丢帧且能继续
  *          3. 一帧分几次到（串口中断常见）
  *          4. 假长度字段不能把缓冲堵死
  ******************************************************************************
  */
#include "frame.h"
#include "crc.h"
#include "test_common.h"

#include <string.h>

/* 造一条帧并喂进去，返回帧长度 */
static uint16_t feed_one(frame_parser_t *p, uint16_t cmd_id, uint8_t seq,
                         const uint8_t *data, uint16_t len)
{
    uint8_t  buf[600];
    uint16_t n = frame_build(buf, sizeof(buf), cmd_id, seq, data, len);

    if (n == 0U)
    {
        return 0U;
    }

    (void)frame_parser_feed(p, buf, n);
    return n;
}

/* ---------------------------------------------------------------- 正常帧 */
static void test_normal_frame(void)
{
    static const uint8_t payload[3] = { 0x11U, 0x22U, 0x33U };
    frame_parser_t p;
    frame_t f;

    frame_parser_reset(&p);

    CHECK_EQ_HEX(feed_one(&p, 0x0201U, 7U, payload, 3U), 12U);
    CHECK(frame_parser_next(&p, &f));
    CHECK_EQ_HEX(f.cmd_id, 0x0201U);
    CHECK_EQ_HEX(f.seq, 7U);
    CHECK_EQ_HEX(f.len, 3U);
    CHECK_EQ_HEX(f.data[0], 0x11U);
    CHECK_EQ_HEX(f.data[1], 0x22U);
    CHECK_EQ_HEX(f.data[2], 0x33U);
    CHECK(!frame_parser_next(&p, &f));      /* 只有一条 */
}

/* ------------------------------------------- 坑 1：data 里全是 0xA5 */
static void test_payload_full_of_sof(void)
{
    static const uint8_t payload[5] = { 0xA5U, 0xA5U, 0xA5U, 0xA5U, 0xA5U };
    frame_parser_t p;
    frame_t f;
    uint32_t i;

    frame_parser_reset(&p);
    (void)feed_one(&p, 0x0202U, 3U, payload, 5U);

    CHECK(frame_parser_next(&p, &f));
    CHECK_EQ_HEX(f.cmd_id, 0x0202U);
    CHECK_EQ_HEX(f.len, 5U);

    for (i = 0U; i < 5U; i++)
    {
        CHECK_EQ_HEX(f.data[i], 0xA5U);
    }
}

/* ------------------------- 坑 1b：流中间有垃圾，仍能找到真帧 */
static void test_resync_after_junk(void)
{
    static const uint8_t junk[4]    = { 0x00U, 0xA5U, 0x33U, 0xA5U };
    static const uint8_t payload[2] = { 0xAAU, 0xBBU };
    frame_parser_t p;
    frame_t f;

    frame_parser_reset(&p);

    (void)frame_parser_feed(&p, junk, 4U);
    (void)feed_one(&p, 0x0203U, 1U, payload, 2U);

    CHECK(frame_parser_next(&p, &f));
    CHECK_EQ_HEX(f.cmd_id, 0x0203U);
    CHECK_EQ_HEX(f.len, 2U);
    CHECK_EQ_HEX(f.data[0], 0xAAU);
    CHECK(p.err_resync > 0U);      /* 确实丢过字节 */
}

/* ------------------------------------- 坑 2：CRC16 错，丢帧但能继续 */
static void test_bad_crc16_discard_and_continue(void)
{
    static const uint8_t payload[2] = { 0x01U, 0x02U };
    uint8_t  buf[600];
    uint16_t n;
    frame_parser_t p;
    frame_t f;

    frame_parser_reset(&p);

    /* 先喂一条被故意改坏的帧 */
    n = frame_build(buf, sizeof(buf), 0x0201U, 9U, payload, 2U);
    buf[n - 1U] ^= 0xFFU;                       /* 破坏 CRC16 */
    (void)frame_parser_feed(&p, buf, n);

    CHECK(!frame_parser_next(&p, &f));
    CHECK(p.err_crc16 > 0U);

    /* 紧接着一条好帧，必须能被解析出来 */
    (void)feed_one(&p, 0x020D, 2U, payload, 2U);
    CHECK(frame_parser_next(&p, &f));
    CHECK_EQ_HEX(f.cmd_id, 0x020DU);
}

/* ------------------------------- 坑 3：一帧分几次到 */
static void test_partial_feed(void)
{
    static const uint8_t payload[4] = { 0xDEU, 0xADU, 0xBEU, 0xEFU };
    uint8_t  buf[600];
    uint16_t n;
    frame_parser_t p;
    frame_t f;

    frame_parser_reset(&p);

    n = frame_build(buf, sizeof(buf), 0x020D, 5U, payload, 4U);

    /* 只喂前 6 字节（不够一整帧） */
    (void)frame_parser_feed(&p, buf, 6U);
    CHECK(!frame_parser_next(&p, &f));          /* 应该「等」，而不是报错 */

    /* 补齐剩下的 */
    (void)frame_parser_feed(&p, &buf[6], (uint16_t)(n - 6U));
    CHECK(frame_parser_next(&p, &f));
    CHECK_EQ_HEX(f.cmd_id, 0x020DU);
    CHECK_EQ_HEX(f.data[3], 0xEFU);
}

/* ------------------------ 坑 3b：逐字节喂（模拟慢速串口中断） */
static void test_byte_by_byte(void)
{
    static const uint8_t payload[3] = { 1U, 2U, 3U };
    uint8_t  buf[600];
    uint16_t n;
    uint16_t i;
    frame_parser_t p;
    frame_t f;
    int got = 0;

    frame_parser_reset(&p);
    n = frame_build(buf, sizeof(buf), 0x0208U, 4U, payload, 3U);

    for (i = 0U; i < n; i++)
    {
        (void)frame_parser_feed(&p, &buf[i], 1U);
        if (frame_parser_next(&p, &f))
        {
            got++;
            CHECK_EQ_HEX(f.cmd_id, 0x0208U);
        }
    }

    CHECK_EQ_HEX(got, 1);
}

/* ------------------------------------------ 连发两条，依次取出 */
static void test_two_frames(void)
{
    static const uint8_t a[1] = { 0xA1U };
    static const uint8_t b[1] = { 0xB2U };
    frame_parser_t p;
    frame_t f;

    frame_parser_reset(&p);

    (void)feed_one(&p, 0x0001U, 1U, a, 1U);
    (void)feed_one(&p, 0x0002U, 2U, b, 1U);

    CHECK(frame_parser_next(&p, &f));
    CHECK_EQ_HEX(f.cmd_id, 0x0001U);
    CHECK(frame_parser_next(&p, &f));
    CHECK_EQ_HEX(f.cmd_id, 0x0002U);
    CHECK(!frame_parser_next(&p, &f));
}

/* ------------------------------ 坑 4：假长度字段不能堵死缓冲 */
static void test_bogus_length(void)
{
    uint8_t fake[8];
    frame_parser_t p;
    frame_t f;

    frame_parser_reset(&p);

    /* 造一个帧头：长度 0xFFFF（远超上限），但 CRC8 是对的 */
    fake[0] = FRAME_SOF;
    fake[1] = 0xFFU;
    fake[2] = 0xFFU;
    fake[3] = 0x01U;
    fake[4] = crc8_calc(fake, 4U);

    (void)frame_parser_feed(&p, fake, 5U);

    CHECK(!frame_parser_next(&p, &f));
    CHECK(p.err_len > 0U);
    CHECK(p.head < FRAME_HEADER_LEN);   /* 已经被丢掉，不会占着缓冲 */
}

/* ---------------------------------------- frame_build 参数保护 */
static void test_build_guards(void)
{
    uint8_t buf[16];
    uint8_t small[8];

    CHECK_EQ_HEX(frame_build(NULL, 16U, 0x0201U, 0U, NULL, 0U), 0U);
    CHECK_EQ_HEX(frame_build(small, sizeof(small), 0x0201U, 0U, NULL, 100U), 0U);
    /* 目标缓冲不够 */
    CHECK_EQ_HEX(frame_build(buf, 4U, 0x0201U, 0U, NULL, 0U), 0U);
    /* data 为 NULL 但 len 非 0 */
    CHECK_EQ_HEX(frame_build(buf, sizeof(buf), 0x0201U, 0U, NULL, 3U), 0U);
}

int main(void)
{
    printf("run: frame\n");
    test_normal_frame();
    test_payload_full_of_sof();
    test_resync_after_junk();
    test_bad_crc16_discard_and_continue();
    test_partial_feed();
    test_byte_by_byte();
    test_two_frames();
    test_bogus_length();
    test_build_guards();
    TEST_SUITE_REPORT("frame");
}
