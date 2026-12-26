/**
  ******************************************************************************
  * @file    vision_proto.h
  * @brief   27AutoAim_ws Jetson <-> 电控 串口协议（17B 下发 / 13B 反馈）
  *
  * 依据：E:\3_Work_Inbox\下载\27AutoAim_ws-电控串口协议交接.md
  *
  * 下发 17 字节：
  *   [0]=0x42 [1]=0x21 [2]=0x11 | f32 yaw | f32 pitch | f32 depth (m)
  *   [15]=controlFlag（仅 bit0 有效） | [16]=checksum
  * 反馈 13 字节：
  *   [0]=0x42 [1]=0x21 [2]=0x0D | f32 yaw | f32 pitch | [11]=0xFF | [12]=checksum
  *
  * 所有 float 为 IEEE754 小端；角度单位 rad。checksum = 校验字节之前所有
  * 字节按 uint8 累加取低 8 位（含帧头）。本模块纯逻辑，不依赖 HAL。
  ******************************************************************************
  */
#ifndef VISION_PROTO_H
#define VISION_PROTO_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define VISION_HEAD                 0x42U
#define VISION_CMD                  0x21U
#define VISION_CMD_LEN_FIELD        0x11U   /**< 17 */
#define VISION_FB_LEN_FIELD         0x0DU   /**< 13 */

#define VISION_CMD_FRAME_LEN        17U
#define VISION_FB_FRAME_LEN         13U

#define VISION_FLAG_TARGET_VALID    0x01U   /**< controlFlag bit0 */
#define VISION_FB_MARKER            0xFFU

/** 解码后的 17 字节下发帧 */
typedef struct
{
    float   yaw_rad;
    float   pitch_rad;
    float   depth_m;
    uint8_t control_flag;
    /** true 仅当 bit0=1 且 depth>1e-6f：只有这种帧才允许更新云台目标。
     *  controlFlag=0 / depth=0 是上位机表示“无效目标”的方式，必须保持。 */
    bool    target_valid;
} vision_cmd_t;

/**
 * @brief 计算校验和（length 为参与累加的字节数，不含最后的校验字节）
 */
uint8_t vision_checksum(const uint8_t *data, uint16_t length);

/**
 * @brief 解析并校验一条下发帧
 * @param frame 完整帧，含帧头与校验字节
 * @param length 必须是 VISION_CMD_FRAME_LEN
 * @param out 解析结果（仅在返回 true 时写入）
 * @return 帧头/命令/长度/校验/有限性/非负距离任一不通过为 false
 */
bool vision_cmd_decode(const uint8_t *frame, uint16_t length, vision_cmd_t *out);

/**
 * @brief 编码一条 13 字节反馈帧
 * @return 写入的字节数（成功固定为 13）；角度非有限或缓冲不足返回 0
 */
uint16_t vision_fb_encode(float yaw_rad, float pitch_rad,
                          uint8_t *out, uint16_t out_size);

#ifdef __cplusplus
}
#endif

#endif /* VISION_PROTO_H */
