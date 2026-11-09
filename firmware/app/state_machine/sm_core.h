/**
  ******************************************************************************
  * @file    sm_core.h
  * @brief   表驱动状态机引擎（通用，不含业务）
  *
  * 职责
  *   提供「当前状态 + 事件 → 新状态」的通用机制，行为全部由两张数据表描述：
  *     states[] —— 每个状态的名称、超时时间、超时去向、进入动作
  *     trans[]  —— 迁移规则：从哪来、什么事件、去哪、守卫条件
  *   引擎本身不含任何业务判断，换兵种只换表。
  *
  * 对外接口
  *   sm_init()          绑定表并置初始状态
  *   sm_dispatch()      投递一个事件
  *   sm_tick_timeout()  处理状态超时（由周期任务调用）
  *   sm_state() / sm_state_name() / sm_time_in_state()  查询
  *
  * 依赖
  *   仅 stdint/stdbool。无 HAL、无 RTOS、无动态内存。
  *
  * 已知限制
  *   1. 迁移表按**顺序**匹配，第一个满足的生效。
  *      因此安全类迁移必须写在最前面 —— 这是刻意的，让优先级在数据里可见。
  *   2. 不做事件排队；一个事件一次 dispatch。需要队列的由上层做。
  *   3. 超时只处理「当前状态」；进入动作 on_enter 在迁移完成后调用一次。
  *
  * 为什么是纯函数
  *   状态机不碰硬件、不读全局量，所有输入都从参数进来，
  *   所以可以在 PC 上穷举所有 (状态, 事件) 组合。
  ******************************************************************************
  */
#ifndef APP_STATE_MACHINE_SM_CORE_H
#define APP_STATE_MACHINE_SM_CORE_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef uint16_t sm_state_t;
typedef uint16_t sm_event_t;

/** 无效状态（表里表示「没有」） */
#define SM_STATE_NONE   0xFFFFU
/** 通配状态：迁移表的 from 填它表示「任意状态」 */
#define SM_STATE_ANY    0xFFFEU

struct sm_machine;

typedef bool (*sm_guard_fn)(const struct sm_machine *m, const void *ctx);
typedef void (*sm_action_fn)(struct sm_machine *m, void *ctx);

/**
 * @brief 状态定义
 */
typedef struct
{
    sm_state_t    state;
    const char   *name;
    sm_state_t    on_timeout;   /**< 超时去向；SM_STATE_NONE 表示不设超时 */
    uint32_t      timeout_ms;   /**< 停留超时时间；0 表示不限 */
    sm_action_fn  on_enter;     /**< 进入该状态时调用一次，可为 NULL */
} sm_state_def_t;

/**
 * @brief 迁移规则
 */
typedef struct
{
    sm_state_t   from;          /**< 起始状态，或 SM_STATE_ANY */
    sm_event_t   event;
    sm_state_t   to;
    sm_guard_fn  guard;         /**< 返回 false 则本条不生效，可为 NULL（视为通过） */
} sm_trans_def_t;

/**
 * @brief 状态机定义（两张表）
 */
typedef struct
{
    const sm_state_def_t *states;
    uint16_t              state_count;
    const sm_trans_def_t *trans;
    uint16_t              trans_count;
} sm_def_t;

/**
 * @brief 状态机实例
 */
typedef struct sm_machine
{
    const sm_def_t *def;
    sm_state_t      current;
    uint32_t        entered_at_ms;
    uint32_t        transition_count;   /**< 迁移次数，用于诊断「抖动」 */
    uint32_t        rejected_count;     /**< 事件被守卫拒绝的次数 */
} sm_machine_t;

/**
 * @brief 初始化
 * @param now_ms 当前时间（毫秒）
 */
void sm_init(sm_machine_t *m, const sm_def_t *def, sm_state_t initial, uint32_t now_ms);

/**
 * @brief 投递事件
 * @return true = 发生了迁移
 */
bool sm_dispatch(sm_machine_t *m, sm_event_t event, uint32_t now_ms, void *ctx);

/**
 * @brief 检查并处理状态超时
 * @return true = 因超时发生了迁移
 * @note  由周期任务调用（例如 10 ms 一次），不要在事件里顺带做
 */
bool sm_tick_timeout(sm_machine_t *m, uint32_t now_ms, void *ctx);

/**
 * @brief 当前状态
 */
sm_state_t sm_state(const sm_machine_t *m);

/**
 * @brief 当前状态名（调试/日志用，找不到返回 "?"）
 */
const char *sm_state_name(const sm_machine_t *m);

/**
 * @brief 在当前状态停留的毫秒数
 */
uint32_t sm_time_in_state(const sm_machine_t *m, uint32_t now_ms);

/**
 * @brief 强制切到某状态（仅用于上电初始化、安全兜底）
 * @return 目标状态是否存在
 */
bool sm_force(sm_machine_t *m, sm_state_t to, uint32_t now_ms, void *ctx);

#ifdef __cplusplus
}
#endif

#endif /* APP_STATE_MACHINE_SM_CORE_H */
