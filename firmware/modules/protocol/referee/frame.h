/**
  ******************************************************************************
  * @file    frame.h
  * @brief   裁判系统串口帧的流式解析（含重同步）
  *
  * 职责
  *   把串口收到的连续字节流，切分成一条条完整的协议帧。
  *
  * 对外接口
  *   frame_parser_reset()   复位
  *   frame_parser_feed()    喂入收到的字节（可在 ISR 或任务里调用）
  *   frame_parser_next()    取出下一条完整帧，没有则返回 false
  *   frame_build()          按协议组一条帧（发送用，测试也用）
  *
  * 依赖
  *   仅 crc.h + stdint。不依赖 HAL、不依赖 RTOS、不用 malloc。
  *
  * 已知限制
  *   1. frame_t::data 指向解析器内部缓冲，**在下一次 feed()/next() 之前有效**。
  *      需要跨调用保存的，调用方自己 copy。
  *   2. 单缓冲 512 字节，同时只服务一条数据链路。两路串口要各用一个实例。
  *   3. 不做超时；链路是否失联由上层用「0x0201 到达间隔」判断。
  *
  * 为什么必须重同步
  *   0xA5 会出现在 data 里（血量 0xA5A5、功率 0x00A5 都可能）。
  *   所以「看到 0xA5 就是帧头」是错的，必须用 CRC8 确认。
  *   且任何一步校验失败只丢 1 字节、不丢整帧 —— 假帧头后面紧跟的可能就是真帧头。
  ******************************************************************************
  */
#ifndef MODULES_PROTOCOL_REFEREE_FRAME_H
#define MODULES_PROTOCOL_REFEREE_FRAME_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

#define FRAME_SOF           0xA5U       /**< 帧起始字节 */
#define FRAME_HEADER_LEN    5U          /**< SOF + len(2) + seq + crc8 */
#define FRAME_CMDID_LEN     2U
#define FRAME_TAIL_LEN      2U          /**< CRC16 */

/** 协议规定：data_length 上限 = 512 - 5 - 2 - 2 = 503 */
#define FRAME_MAX_DATA      503U

/** 解析器缓冲大小（必须 >= 一条最长帧） */
#define FRAME_BUF_SIZE      512U

/**
 * @brief 一条已解析出来的帧
 */
typedef struct
{
    uint16_t       cmd_id;   /**< 命令码，如 0x0201 */
    uint8_t        seq;      /**< 包序号 */
    uint16_t       len;      /**< data 长度 */
    const uint8_t *data;     /**< 指向解析器内部缓冲，见"已知限制 1" */
} frame_t;

/**
 * @brief 解析器实例
 * @note  两路串口（常规链路 / 图传链路）要各用一个实例，不能共用
 */
typedef struct
{
    uint8_t  buf[FRAME_BUF_SIZE];
    uint16_t head;          /**< 已缓存的字节数 */

    /* 诊断计数：现场调参时有奇效，能区分「没数据」和「全是坏帧」 */
    uint16_t err_crc8;      /**< 帧头 CRC8 失败次数 */
    uint16_t err_crc16;     /**< 整帧 CRC16 失败次数 */
    uint16_t err_len;       /**< data_length 超限次数 */
    uint16_t err_resync;    /**< 丢弃的非帧头字节数 */
} frame_parser_t;

/**
 * @brief 复位解析器（清空缓冲与计数）
 */
void frame_parser_reset(frame_parser_t *p);

/**
 * @brief 喂入收到的字节
 * @return 实际接收的字节数（缓冲满时可能小于 len）
 * @note  缓冲满且无法解析时，内部会自动丢掉最前面的字节以腾出空间
 */
uint16_t frame_parser_feed(frame_parser_t *p, const uint8_t *data, uint16_t len);

/**
 * @brief 取出下一条完整帧
 * @param p   解析器
 * @param out 输出帧
 * @return true = 取到一条；false = 数据还不够，等下次 feed
 * @note  取到帧后内部已把该帧从缓冲移除
 */
bool frame_parser_next(frame_parser_t *p, frame_t *out);

/**
 * @brief 按协议组一条帧（发送 0x0301 / 0x0307 以及测试造帧用）
 * @param dst     输出缓冲
 * @param dst_cap 输出缓冲容量
 * @param cmd_id  命令码
 * @param seq     序号
 * @param data    数据段（可为 NULL，此时 len 必须为 0）
 * @param len     数据段长度
 * @return 写入的字节数；失败返回 0
 */
uint16_t frame_build(uint8_t *dst, uint16_t dst_cap,
                     uint16_t cmd_id, uint8_t seq,
                     const uint8_t *data, uint16_t len);

#ifdef __cplusplus
}
#endif

#endif /* MODULES_PROTOCOL_REFEREE_FRAME_H */
