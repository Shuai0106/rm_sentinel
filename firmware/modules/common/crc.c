/**
  ******************************************************************************
  * @file    crc.c
  * @brief   CRC8 / CRC16 实现（纯逻辑，无硬件依赖，可在 PC 上单测）
  ******************************************************************************
  */
#include "crc.h"

#include <stddef.h>

uint8_t crc8_update(uint8_t crc, const uint8_t *data, uint32_t len)
{
    uint32_t i;
    uint32_t bit;

    if (data == NULL)
    {
        return crc;
    }

    for (i = 0U; i < len; i++)
    {
        crc ^= data[i];
        for (bit = 0U; bit < 8U; bit++)
        {
            if ((crc & 0x01U) != 0U)
            {
                crc = (uint8_t)((crc >> 1) ^ CRC8_POLY);
            }
            else
            {
                crc = (uint8_t)(crc >> 1);
            }
        }
    }

    return crc;
}

uint8_t crc8_calc(const uint8_t *data, uint32_t len)
{
    return crc8_update(CRC8_INIT, data, len);
}

uint16_t crc16_update(uint16_t crc, const uint8_t *data, uint32_t len)
{
    uint32_t i;
    uint32_t bit;

    if (data == NULL)
    {
        return crc;
    }

    for (i = 0U; i < len; i++)
    {
        crc ^= (uint16_t)data[i];
        for (bit = 0U; bit < 8U; bit++)
        {
            if ((crc & 0x0001U) != 0U)
            {
                crc = (uint16_t)((crc >> 1) ^ CRC16_POLY);
            }
            else
            {
                crc = (uint16_t)(crc >> 1);
            }
        }
    }

    return crc;
}

uint16_t crc16_calc(const uint8_t *data, uint32_t len)
{
    return crc16_update(CRC16_INIT, data, len);
}
