/**
  ******************************************************************************
  * @file    sm_sentry.h
  * @brief   哨兵行为态机：状态、事件、迁移表
  *
  * 职责
  *   定义「哨兵这台车有哪几种行为态」「哪些事情会让它切换」「切换的条件」。
  *   只描述行为骨架，不含控制量计算。
  *
  * 对外接口
  *   sm_sentry_def()   取得迁移表，交给 sm_core 使用
  *
  * 依赖
  *   sm_core.h
  *
  * 三层状态的说明
  *   本文档实现的是 **L1 行为态**（车在干什么）。
  *   L0 安全态（电机使能/禁用）与 L2 操作模式（AUTO/SEMI）不在这里，
  *   它们不参与「行为切换」，而是一直压在上面的门控条件。
  *
  * 防卡死设计（对应复盘「超电离线后状态机卡死」）
  *   1. EV_SAFETY_TRIP 对任意状态生效，且排在迁移表第一位
  *   2. 交战 8 s 无目标自动回索敌；索敌 15 s 回巡逻
  *   3. 过障 10 s 未完成视为卡住，直接回安全态
  ******************************************************************************
  */
#ifndef APP_STATE_MACHINE_SM_SENTRY_H
#define APP_STATE_MACHINE_SM_SENTRY_H

#include <stdint.h>
#include <stdbool.h>

#include "sm_core.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ============================== 状态 ==================================== */
#define SM_SENTRY_SAFE          0U   /**< 安全态：电机不出力 */
#define SM_SENTRY_IDLE          1U   /**< 未开赛 / 已结束 */
#define SM_SENTRY_PATROL        2U   /**< 巡逻 */
#define SM_SENTRY_SEARCH        3U   /**< 索敌（云台扫描） */
#define SM_SENTRY_ENGAGE        4U   /**< 交战 */
#define SM_SENTRY_TRAVERSE      5U   /**< 正在通过起伏路段/台阶 */
#define SM_SENTRY_REPOSITION    6U   /**< 重定位 / 脱离 */
#define SM_SENTRY_CALIB         7U   /**< 标定 */
#define SM_SENTRY_TELEOP        8U   /**< 调试接管 */

/* ============================== 事件 ==================================== */
#define SM_EV_NONE              0U
#define SM_EV_GAME_START        1U
#define SM_EV_GAME_END          2U
#define SM_EV_SAFETY_TRIP       3U   /**< 安全守卫触发（优先级最高） */
#define SM_EV_SAFETY_CLEAR      4U   /**< 安全条件恢复 */
#define SM_EV_TARGET_FOUND      5U
#define SM_EV_TARGET_LOST       6U
#define SM_EV_TERRAIN_ENTER     7U
#define SM_EV_TERRAIN_DONE      8U
#define SM_EV_TERRAIN_STUCK     9U
#define SM_EV_NAV_UNREACHABLE   10U
#define SM_EV_CMD_CALIB         11U
#define SM_EV_CMD_TELEOP        12U
#define SM_EV_CMD_AUTO          13U

/**
 * @brief 迁移民移的判定上下文
 */
typedef struct
{
    bool target_valid;   /**< 有可信目标（上位机给的且通过敌我校验） */
    bool can_shoot;      /**< 热量/弹量允许开火 */
    bool terrain_ok;     /**< 地形可通过 */
    bool nav_ok;         /**< 导航可用 */
    bool manual_allowed; /**< 当前是否允许人工接管（仅赛前调试） */
} sm_sentry_ctx_t;

/**
 * @brief 取得哨兵的状态机定义
 */
const sm_def_t *sm_sentry_def(void);

/**
 * @brief 事件名（日志用）
 */
const char *sm_sentry_event_name(sm_event_t ev);

#ifdef __cplusplus
}
#endif

#endif /* APP_STATE_MACHINE_SM_SENTRY_H */
