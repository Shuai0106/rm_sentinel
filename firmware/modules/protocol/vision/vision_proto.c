/**
  ******************************************************************************
  * @file    vision_proto.c
  * @brief   27AutoAim_ws 串口协议编解码
  ******************************************************************************
  */
#include "vision_proto.h"

#include <math.h>
#include <string.h>

uint8_t vision_checksum(const uint8_t *data, uint16_t length)
{
    uint32_t sum = 0U;
    uint16_t i;

    if (data == NULL)
    {
        return 0U;
    }
    for (i = 0U; i < length; ++i)
    {
        sum += data[i];
    }
    return (uint8_t)(sum & 0xFFU);
}

/* STM32F407 与 PC 都是小端；直接 memcpy 得到协议要的 IEEE754 小端字节序 */
static float vision_read_f32(const uint8_t *p)
{
    float v;

    memcpy(&v, p, sizeof(v));
    return v;
}

static void vision_write_f32(uint8_t *p, float v)
{
    memcpy(p, &v, sizeof(v));
}

bool vision_cmd_decode(const uint8_t *frame, uint16_t length, vision_cmd_t *out)
{
    vision_cmd_t tmp;

    if ((frame == NULL) || (out == NULL) ||
        (length != VISION_CMD_FRAME_LEN))
    {
        return false;
    }
    if ((frame[0] != VISION_HEAD) || (frame[1] != VISION_CMD) ||
        (frame[2] != VISION_CMD_LEN_FIELD))
    {
        return false;
    }
    if (vision_checksum(frame, (uint16_t)(VISION_CMD_FRAME_LEN - 1U)) !=
        frame[VISION_CMD_FRAME_LEN - 1U])
    {
        return false;
    }

    tmp.yaw_rad     = vision_read_f32(&frame[3]);
    tmp.pitch_rad   = vision_read_f32(&frame[7]);
    tmp.depth_m     = vision_read_f32(&frame[11]);
    tmp.control_flag = frame[15];

    if ((!isfinite(tmp.yaw_rad)) || (!isfinite(tmp.pitch_rad)) ||
        (!isfinite(tmp.depth_m)))
    {
        return false;
    }
    if (tmp.depth_m < 0.0f)
    {
        return false;
    }
    tmp.target_valid = (((tmp.control_flag & VISION_FLAG_TARGET_VALID) != 0U) &&
                        (tmp.depth_m > 1e-6f));

    *out = tmp;
    return true;
}

uint16_t vision_fb_encode(float yaw_rad, float pitch_rad,
                          uint8_t *out, uint16_t out_size)
{
    if ((out == NULL) || (out_size < VISION_FB_FRAME_LEN))
    {
        return 0U;
    }
    if ((!isfinite(yaw_rad)) || (!isfinite(pitch_rad)))
    {
        return 0U;
    }

    out[0] = VISION_HEAD;
    out[1] = VISION_CMD;
    out[2] = VISION_FB_LEN_FIELD;
    vision_write_f32(&out[3], yaw_rad);
    vision_write_f32(&out[7], pitch_rad);
    out[11] = VISION_FB_MARKER;
    out[12] = vision_checksum(out, (uint16_t)(VISION_FB_FRAME_LEN - 1U));
    return VISION_FB_FRAME_LEN;
}
