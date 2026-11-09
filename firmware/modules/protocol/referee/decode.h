/**
  ******************************************************************************
  * @file    decode.h
  * @brief   裁判系统帧数据段 → 结构体
  *
  * 职责
  *   把 frame.c 解析出来的 data 指针，按命令码翻译成 referee_regs.h 里的结构体。
  *   只做翻译和长度校验，不保存状态（快照与看门狗在 state.c）。
  *
  * 对外接口
  *   每种帧一个函数，返回 false 表示长度不符，结构体内容不可用。
  *
  * 依赖
  *   frame.h（取 data/len）+ referee_regs.h。无 HAL、无 RTOS、无动态内存。
  *
  * 已知限制
  *   1. 只做长度校验，不做语义校验（例如姿态值 1..3 之外的数照原样透出，
  *      由上层判断，避免解析层替决策层做假设）。
  *   2. 所有字段按小端读取；payload 起点是奇地址，逐字段 memcpy 读取，
  *      不做整结构体直接映射 —— 否则 float 字段会触发 Cortex-M4 的 VFP 非对齐异常。
  ******************************************************************************
  */
#ifndef MODULES_PROTOCOL_REFEREE_DECODE_H
#define MODULES_PROTOCOL_REFEREE_DECODE_H

#include <stdint.h>
#include <stdbool.h>

#include "referee_regs.h"

#ifdef __cplusplus
extern "C" {
#endif

bool referee_decode_game_status(const uint8_t *data, uint16_t len, referee_game_status_t *out);
bool referee_decode_game_result(const uint8_t *data, uint16_t len, referee_game_result_t *out);
bool referee_decode_robot_hp   (const uint8_t *data, uint16_t len, referee_robot_hp_t    *out);
bool referee_decode_warning    (const uint8_t *data, uint16_t len, referee_warning_t     *out);
bool referee_decode_robot_status(const uint8_t *data, uint16_t len, referee_robot_status_t *out);
bool referee_decode_power_heat (const uint8_t *data, uint16_t len, referee_power_heat_t  *out);
bool referee_decode_robot_pos  (const uint8_t *data, uint16_t len, referee_robot_pos_t   *out);
bool referee_decode_buff       (const uint8_t *data, uint16_t len, referee_buff_t        *out);
bool referee_decode_shoot      (const uint8_t *data, uint16_t len, referee_shoot_t       *out);
bool referee_decode_allowance  (const uint8_t *data, uint16_t len, referee_allowance_t   *out);
bool referee_decode_ground_pos (const uint8_t *data, uint16_t len, referee_ground_pos_t  *out);
bool referee_decode_sentry_info(const uint8_t *data, uint16_t len, referee_sentry_info_t *out);

#ifdef __cplusplus
}
#endif

#endif /* MODULES_PROTOCOL_REFEREE_DECODE_H */
