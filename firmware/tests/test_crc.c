/**
  ******************************************************************************
  * @file    test_crc.c
  * @brief   CRC8 / CRC16 单元测试
  *
  * @note    期望值直接取自 2027《通信协议》附录一的官方表，
  *          这样测的是「我们的实现 == 官方表」，不是「实现 == 实现」。
  ******************************************************************************
  */
#include "crc.h"
#include "test_common.h"

/* 官方 CRC8_TAB 前 16 项（协议附录一） */
static const uint8_t k_crc8_tab16[16] =
{
    0x00U, 0x5EU, 0xBCU, 0xE2U, 0x61U, 0x3FU, 0xDDU, 0x83U,
    0xC2U, 0x9CU, 0x7EU, 0x20U, 0xA3U, 0xFDU, 0x1FU, 0x41U,
};

/* 官方 CRC16 表前 8 项（协议附录一，逐项与 PDF token 流核对过） */
static const uint16_t k_crc16_tab8[8] =
{
    0x0000U, 0x1189U, 0x2312U, 0x329BU,
    0x4624U, 0x57ADU, 0x6536U, 0x74BFU,
};

static void test_crc8_table(void)
{
    uint32_t i;

    /* 表项定义：初值为 0，对单字节 i 求 CRC */
    for (i = 0U; i < 16U; i++)
    {
        uint8_t byte = (uint8_t)i;
        CHECK_EQ_HEX(crc8_update(0x00U, &byte, 1U), k_crc8_tab16[i]);
    }
}

static void test_crc16_table(void)
{
    uint32_t i;

    for (i = 0U; i < 8U; i++)
    {
        uint8_t byte = (uint8_t)i;
        CHECK_EQ_HEX(crc16_update(0x0000U, &byte, 1U), k_crc16_tab8[i]);
    }
}

static void test_segmented_equals_oneshot(void)
{
    static const uint8_t data[9] = { 0xA5U, 0x04U, 0x00U, 0x01U, 0x02U, 0x03U, 0x04U, 0x05U, 0x06U };
    uint8_t  c8_oneshot  = crc8_calc(data, sizeof(data));
    uint16_t c16_oneshot = crc16_calc(data, sizeof(data));

    /* 分段累加必须与一次性计算一致（协议里帧头和数据段是分开算的） */
    uint8_t  c8  = crc8_update(CRC8_INIT, data, 4U);
    c8 = crc8_update(c8, data + 4U, (uint32_t)sizeof(data) - 4U);

    uint16_t c16 = crc16_update(CRC16_INIT, data, 4U);
    c16 = crc16_update(c16, data + 4U, (uint32_t)sizeof(data) - 4U);

    CHECK_EQ_HEX(c8, c8_oneshot);
    CHECK_EQ_HEX(c16, c16_oneshot);
}

static void test_null_safe(void)
{
    /* 空指针不能崩，返回初值 */
    CHECK_EQ_HEX(crc8_calc(NULL, 0U), CRC8_INIT);
    CHECK_EQ_HEX(crc16_calc(NULL, 0U), CRC16_INIT);
}

static void test_zero_length(void)
{
    static const uint8_t data[1] = { 0x00U };

    CHECK_EQ_HEX(crc8_calc(data, 0U), CRC8_INIT);
    CHECK_EQ_HEX(crc16_calc(data, 0U), CRC16_INIT);
}

int main(void)
{
    printf("run: crc\n");
    test_crc8_table();
    test_crc16_table();
    test_segmented_equals_oneshot();
    test_null_safe();
    test_zero_length();
    TEST_SUITE_REPORT("crc");
}
