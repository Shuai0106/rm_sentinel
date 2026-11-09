/**
  ******************************************************************************
  * @file    state.h
  * @brief   裁判系统权威快照 + 链路看门狗 + 边沿事件
  *
  * 职责
  *   1. 把 decode.c 解出来的各类帧，汇总成**一份**权威快照，供上层只读
  *   2. 用 0x0201 的到达间隔判断链路是否失联
  *   3. 把「数值变化」翻译成**边沿事件**（只在变化的那一拍产生一次）
  *
  * 对外接口
  *   referee_state_init()      上电初始化
  *   referee_state_on_frame()  每收到一条完整帧调用一次，返回本次产生的事件位
  *   referee_state_tick()      周期调用（建议 10 ms），只做看门狗，返回事件位
  *   referee_state_link_ok()   链路是否正常
  *   referee_state_snapshot()  取只读快照
  *
  * 依赖
  *   frame.h / decode.h / referee_regs.h。无 HAL、无 RTOS、无动态内存。
  *
  * 为什么事件必须边沿触发
  *   电平触发会让「血量一直是 100」每帧投一次事件，10 Hz 下每秒 10 次，
  *   状态机会被同一个事件刷爆。这里用「记住上一拍」的办法，只在跳变时产一次。
  *
  * 为什么首帧不产事件
  *   上电第一帧如果直接和「初值 0」比较，会立刻产生一堆假边沿
  *   （例如 POWER_RESTORED、GAME_START）。所以每类字段第一次到达时只做「primed」，
  *   不产生任何事件。
  ******************************************************************************
  */
#ifndef MODULES_PROTOCOL_REFEREE_STATE_H
#define MODULES_PROTOCOL_REFEREE_STATE_H

#include <stdint.h>
#include <stdbool.h>

#include "frame.h"
#include "referee_regs.h"

#ifdef __cplusplus
extern "C" {
#endif

/** 链路判定：0x0201 超过这么久没到就认为失联（协议 10 Hz，丢包 3%） */
#define REFEREE_LINK_TIMEOUT_MS   300U

/* ============================== 事件位 ================================== */
#define REF_EV_GAME_START       (1UL << 0)  /**< 比赛进入「比赛中」 */
#define REF_EV_GAME_END         (1UL << 1)  /**< 离开「比赛中」 */
#define REF_EV_LINK_LOST        (1UL << 2)  /**< 裁判系统失联（边沿） */
#define REF_EV_LINK_OK          (1UL << 3)  /**< 链路恢复（边沿） */
#define REF_EV_POWER_CUTOFF     (1UL << 4)  /**< 底盘电源被切断（边沿） */
#define REF_EV_POWER_RESTORED   (1UL << 5)  /**< 底盘电源恢复（边沿） */
#define REF_EV_HP_ZERO          (1UL << 6)  /**< 自身血量降到 0（边沿） */
#define REF_EV_HEAT_OVER        (1UL << 7)  /**< 热量触及上限（边沿） */
#define REF_EV_HEAT_CLEAR       (1UL << 8)  /**< 热量回落到上限以下（边沿） */
#define REF_EV_REVIVE_READY     (1UL << 9)  /**< 可以确认复活（边沿） */

/**
 * @brief 快照 + 看门狗状态
 */
typedef struct
{
    /* ---- 权威快照（上层只读） ---- */
    referee_game_status_t  game;
    referee_robot_hp_t     hp;
    referee_warning_t      warning;
    referee_robot_status_t status;
    referee_power_heat_t   power;
    referee_robot_pos_t    pos;
    referee_buff_t         buff;
    referee_allowance_t    allowance;
    referee_ground_pos_t   ground;
    referee_sentry_info_t  sentry;

    /* ---- 链路 ---- */
    uint32_t last_status_ms;   /**< 0x0201 最近一次到达的时刻 */
    bool     link_ok;
    bool     link_primed;      /**< 是否收到过 0x0201 */

    /* ---- 边沿检测用的上一拍 ---- */
    uint8_t  prev_game_progress;
    bool     prev_power_chassis_on;
    uint16_t prev_hp;
    bool     prev_heat_over;
    bool     prev_revive_ready;

    bool     primed_game;
    bool     primed_status;
    bool     primed_power;
    bool     primed_sentry;

    /* ---- 诊断 ---- */
    uint32_t frame_count;      /**< 收到的完整帧总数 */
    uint32_t decode_error;     /**< 长度不符导致的解码失败次数 */
    uint32_t unknown_cmd;      /**< 未处理的命令码次数 */
} referee_state_t;

/**
 * @brief 初始化
 */
void referee_state_init(referee_state_t *st, uint32_t now_ms);

/**
 * @brief 处理一条完整帧
 * @return 本次产生的事件位（REF_EV_* 的按位或），无事件返回 0
 */
uint32_t referee_state_on_frame(referee_state_t *st, const frame_t *f, uint32_t now_ms);

/**
 * @brief 周期检查链路
 * @return 事件位
 * @note  必须由周期任务调用；只在 on_frame 里检查是不够的 ——
 *        链路完全断开时根本没有帧进来，也就没有人调用 on_frame。
 */
uint32_t referee_state_tick(referee_state_t *st, uint32_t now_ms);

/**
 * @brief 链路是否正常
 */
bool referee_state_link_ok(const referee_state_t *st);

/**
 * @brief 取只读快照
 */
const referee_state_t *referee_state_snapshot(const referee_state_t *st);

#ifdef __cplusplus
}
#endif

#endif /* MODULES_PROTOCOL_REFEREE_STATE_H */
