/**
  ******************************************************************************
  * @file    frame.c
  * @brief   裁判系统串口帧的流式解析（含重同步）
  *
  * 帧结构（2027 协议 表 1-2 ~ 1-4）：
  *
  *   偏移 0     SOF = 0xA5
  *   偏移 1-2   data_length（小端，只算 data 的长度）
  *   偏移 3     seq
  *   偏移 4     CRC8（覆盖偏移 0..3）
  *   偏移 5-6   cmd_id（小端）
  *   偏移 7..   data
  *   最后 2 字节 CRC16（覆盖整帧除末两字节，小端）
  *
  * 解析策略：找帧头 → 验 CRC8 → 检查长度 → 等够 → 验 CRC16 → 交付
  * 任何一步失败只丢 1 字节，然后重新从找帧头开始（重同步）。
  ******************************************************************************
  */
#include "frame.h"

#include "crc.h"

#include <stddef.h>
#include <string.h>

/* 缓冲里丢掉最前面的 n 个字节 */
static void frame_drop_front(frame_parser_t *p, uint16_t n)
{
    if (n >= p->head)
    {
        p->head = 0U;
        return;
    }

    p->head = (uint16_t)(p->head - n);
    (void)memmove(p->buf, &p->buf[n], p->head);
}

void frame_parser_reset(frame_parser_t *p)
{
    if (p == NULL)
    {
        return;
    }

    p->head       = 0U;
    p->err_crc8   = 0U;
    p->err_crc16  = 0U;
    p->err_len    = 0U;
    p->err_resync = 0U;
}

uint16_t frame_parser_feed(frame_parser_t *p, const uint8_t *data, uint16_t len)
{
    uint16_t space;
    uint16_t n;

    if ((p == NULL) || (data == NULL) || (len == 0U))
    {
        return 0U;
    }

    /* 缓冲满了先腾地方：丢掉最前面的字节，宁可错也绝不死锁 */
    if (p->head >= FRAME_BUF_SIZE)
    {
        frame_drop_front(p, 1U);
        p->err_resync++;
    }

    space = (uint16_t)(FRAME_BUF_SIZE - p->head);
    n     = (len < space) ? len : space;

    (void)memcpy(&p->buf[p->head], data, n);
    p->head = (uint16_t)(p->head + n);

    return n;
}

bool frame_parser_next(frame_parser_t *p, frame_t *out)
{
    uint16_t dlen;
    uint16_t total;
    uint16_t crc_calc;
    uint16_t crc_recv;

    if ((p == NULL) || (out == NULL))
    {
        return false;
    }

    for (;;)
    {
        /* 至少要有帧头 5 字节才能做任何判断 */
        if (p->head < FRAME_HEADER_LEN)
        {
            return false;
        }

        /* --- 1. 找帧头 ------------------------------------------------- */
        if (p->buf[0] != FRAME_SOF)
        {
            frame_drop_front(p, 1U);
            p->err_resync++;
            continue;
        }

        /* --- 2. 验帧头 CRC8 -------------------------------------------- */
        if (crc8_calc(p->buf, FRAME_HEADER_LEN - 1U) != p->buf[FRAME_HEADER_LEN - 1U])
        {
            frame_drop_front(p, 1U);
            p->err_crc8++;
            continue;
        }

        /* --- 3. 检查数据长度 ------------------------------------------- */
        dlen = (uint16_t)((uint16_t)p->buf[1] | ((uint16_t)p->buf[2] << 8));

        if (dlen > FRAME_MAX_DATA)
        {
            frame_drop_front(p, 1U);
            p->err_len++;
            continue;
        }

        total = (uint16_t)(FRAME_HEADER_LEN + FRAME_CMDID_LEN + dlen + FRAME_TAIL_LEN);

        /* --- 4. 数据还没收全，等下次 feed ------------------------------- */
        if (p->head < total)
        {
            /* 缓冲已被这条「疑似超长帧」占满，说明长度字段是假的，丢掉重来 */
            if (p->head >= FRAME_BUF_SIZE)
            {
                frame_drop_front(p, 1U);
                p->err_len++;
                continue;
            }
            return false;
        }

        /* --- 5. 验整帧 CRC16 ------------------------------------------- */
        crc_calc = crc16_calc(p->buf, (uint32_t)(total - FRAME_TAIL_LEN));
        crc_recv = (uint16_t)((uint16_t)p->buf[total - 2U] | ((uint16_t)p->buf[total - 1U] << 8));

        if (crc_calc != crc_recv)
        {
            frame_drop_front(p, 1U);
            p->err_crc16++;
            continue;
        }

        /* --- 6. 交付 --------------------------------------------------- */
        out->seq    = p->buf[3];
        out->cmd_id = (uint16_t)((uint16_t)p->buf[5] | ((uint16_t)p->buf[6] << 8));
        out->len    = dlen;
        out->data   = &p->buf[FRAME_HEADER_LEN + FRAME_CMDID_LEN];

        /* 缓冲后移：把这条帧移出去，后续数据前移 */
        if (total >= p->head)
        {
            p->head = 0U;
        }
        else
        {
            uint16_t rest = (uint16_t)(p->head - total);
            (void)memmove(p->buf, &p->buf[total], rest);
            p->head = rest;
        }

        return true;
    }
}

uint16_t frame_build(uint8_t *dst, uint16_t dst_cap,
                     uint16_t cmd_id, uint8_t seq,
                     const uint8_t *data, uint16_t len)
{
    uint16_t total;
    uint16_t crc;

    if (dst == NULL)
    {
        return 0U;
    }

    if (len > FRAME_MAX_DATA)
    {
        return 0U;
    }

    if ((data == NULL) && (len != 0U))
    {
        return 0U;
    }

    total = (uint16_t)(FRAME_HEADER_LEN + FRAME_CMDID_LEN + len + FRAME_TAIL_LEN);

    if (total > dst_cap)
    {
        return 0U;
    }

    dst[0] = FRAME_SOF;
    dst[1] = (uint8_t)(len & 0xFFU);
    dst[2] = (uint8_t)((len >> 8) & 0xFFU);
    dst[3] = seq;
    dst[4] = crc8_calc(dst, 4U);

    dst[5] = (uint8_t)(cmd_id & 0xFFU);
    dst[6] = (uint8_t)((cmd_id >> 8) & 0xFFU);

    if (len != 0U)
    {
        (void)memcpy(&dst[7], data, len);
    }

    crc = crc16_calc(dst, (uint32_t)(total - FRAME_TAIL_LEN));
    dst[total - 2U] = (uint8_t)(crc & 0xFFU);
    dst[total - 1U] = (uint8_t)((crc >> 8) & 0xFFU);

    return total;
}
