/**
  ******************************************************************************
  * @file    sm_sentry.c
  * @brief   哨兵行为态机：状态表与迁移表
  *
  * @note    迁移表**按顺序匹配**，第一个满足的生效。
  *          因此顺序本身就是优先级，读代码时从上往下读即可：
  *            安全类 → 比赛流程 → 地形 → 目标 → 人工接管
  ******************************************************************************
  */
#include "sm_sentry.h"

#include <stddef.h>

/* =============================== 守卫 ==================================== */

/** 目标存在且允许开火，才进交战 */
static bool guard_target(const sm_machine_t *m, const void *ctx)
{
    const sm_sentry_ctx_t *c = (const sm_sentry_ctx_t *)ctx;

    (void)m;
    return (c != NULL) &&
           (c->target_valid) &&
           (c->can_shoot) &&
           (c->nav_ok);
}

/** 地形可通过才进入过障 */
static bool guard_terrain(const sm_machine_t *m, const void *ctx)
{
    const sm_sentry_ctx_t *c = (const sm_sentry_ctx_t *)ctx;

    (void)m;
    return (c != NULL) && (c->terrain_ok);
}

/** 允许人工接管（仅赛前调试） */
static bool guard_manual(const sm_machine_t *m, const void *ctx)
{
    const sm_sentry_ctx_t *c = (const sm_sentry_ctx_t *)ctx;

    (void)m;
    return (c != NULL) && (c->manual_allowed);
}

/* ============================ 状态表 ===================================== */

static const sm_state_def_t k_states[] =
{
    /*  state                name            on_timeout          timeout   on_enter */
    { SM_SENTRY_SAFE,       "SAFE",         SM_STATE_NONE,           0U, NULL },
    { SM_SENTRY_IDLE,       "IDLE",         SM_STATE_NONE,           0U, NULL },
    { SM_SENTRY_PATROL,     "PATROL",       SM_SENTRY_REPOSITION, 60000U, NULL },
    { SM_SENTRY_SEARCH,     "SEARCH",       SM_SENTRY_PATROL,     15000U, NULL },
    { SM_SENTRY_ENGAGE,     "ENGAGE",       SM_SENTRY_SEARCH,      8000U, NULL },
    { SM_SENTRY_TRAVERSE,   "TRAVERSE",     SM_SENTRY_SAFE,       10000U, NULL },
    { SM_SENTRY_REPOSITION, "REPOSITION",   SM_SENTRY_SEARCH,      8000U, NULL },
    { SM_SENTRY_CALIB,      "CALIB",        SM_STATE_NONE,           0U, NULL },
    { SM_SENTRY_TELEOP,     "TELEOP",       SM_STATE_NONE,           0U, NULL },
};

#define SM_SENTRY_STATE_COUNT   ((uint16_t)(sizeof(k_states) / sizeof(k_states[0])))

/* ============================ 迁移表 ===================================== */
/*
 * 顺序即优先级：
 *   1) 安全
 *   2) 人工接管入口
 *   3) 比赛流程
 *   4) 地形
 *   5) 目标
 *   6) 兜底
 */
static const sm_trans_def_t k_trans[] =
{
    /* --- 1. 安全：任意状态都能被拉进 SAFE ------------------------------- */
    { SM_STATE_ANY,          SM_EV_SAFETY_TRIP,   SM_SENTRY_SAFE,      NULL },

    /* --- 2. 人工接管 ----------------------------------------------------- */
    { SM_STATE_ANY,          SM_EV_CMD_TELEOP,    SM_SENTRY_TELEOP,    guard_manual },
    { SM_SENTRY_TELEOP,      SM_EV_CMD_AUTO,      SM_SENTRY_IDLE,      NULL },
    { SM_STATE_ANY,          SM_EV_CMD_CALIB,     SM_SENTRY_CALIB,     guard_manual },
    { SM_SENTRY_CALIB,       SM_EV_CMD_AUTO,      SM_SENTRY_IDLE,      NULL },

    /* --- 3. 比赛流程 ----------------------------------------------------- */
    { SM_SENTRY_SAFE,        SM_EV_SAFETY_CLEAR,  SM_SENTRY_IDLE,      NULL },
    { SM_STATE_ANY,          SM_EV_GAME_END,      SM_SENTRY_IDLE,      NULL },
    { SM_SENTRY_IDLE,        SM_EV_GAME_START,    SM_SENTRY_PATROL,    NULL },

    /* --- 4. 地形（优先级高于索敌：过坎时不该追人） ----------------------- */
    { SM_STATE_ANY,          SM_EV_TERRAIN_ENTER, SM_SENTRY_TRAVERSE,  guard_terrain },
    { SM_SENTRY_TRAVERSE,    SM_EV_TERRAIN_DONE,  SM_SENTRY_SEARCH,    NULL },
    { SM_SENTRY_TRAVERSE,    SM_EV_TERRAIN_STUCK, SM_SENTRY_SAFE,      NULL },

    /* --- 5. 目标 --------------------------------------------------------- */
    { SM_SENTRY_PATROL,      SM_EV_TARGET_FOUND,  SM_SENTRY_ENGAGE,    guard_target },
    { SM_SENTRY_PATROL,      SM_EV_TARGET_FOUND,  SM_SENTRY_SEARCH,    NULL },
    { SM_SENTRY_SEARCH,      SM_EV_TARGET_FOUND,  SM_SENTRY_ENGAGE,    guard_target },
    { SM_SENTRY_REPOSITION,  SM_EV_TARGET_FOUND,  SM_SENTRY_ENGAGE,    guard_target },
    { SM_SENTRY_ENGAGE,      SM_EV_TARGET_LOST,   SM_SENTRY_SEARCH,    NULL },

    /* --- 6. 导航异常 / 兜底 ---------------------------------------------- */
    { SM_SENTRY_PATROL,      SM_EV_NAV_UNREACHABLE, SM_SENTRY_REPOSITION, NULL },
    { SM_SENTRY_SEARCH,      SM_EV_NAV_UNREACHABLE, SM_SENTRY_REPOSITION, NULL },
    { SM_SENTRY_ENGAGE,      SM_EV_NAV_UNREACHABLE, SM_SENTRY_REPOSITION, NULL },
    { SM_SENTRY_REPOSITION,  SM_EV_TERRAIN_STUCK,   SM_SENTRY_SAFE,       NULL },
};

#define SM_SENTRY_TRANS_COUNT   ((uint16_t)(sizeof(k_trans) / sizeof(k_trans[0])))

static const sm_def_t k_def =
{
    k_states, SM_SENTRY_STATE_COUNT,
    k_trans,  SM_SENTRY_TRANS_COUNT,
};

const sm_def_t *sm_sentry_def(void)
{
    return &k_def;
}

const char *sm_sentry_event_name(sm_event_t ev)
{
    switch (ev)
    {
        case SM_EV_NONE:             return "NONE";
        case SM_EV_GAME_START:       return "GAME_START";
        case SM_EV_GAME_END:         return "GAME_END";
        case SM_EV_SAFETY_TRIP:      return "SAFETY_TRIP";
        case SM_EV_SAFETY_CLEAR:     return "SAFETY_CLEAR";
        case SM_EV_TARGET_FOUND:     return "TARGET_FOUND";
        case SM_EV_TARGET_LOST:      return "TARGET_LOST";
        case SM_EV_TERRAIN_ENTER:    return "TERRAIN_ENTER";
        case SM_EV_TERRAIN_DONE:     return "TERRAIN_DONE";
        case SM_EV_TERRAIN_STUCK:    return "TERRAIN_STUCK";
        case SM_EV_NAV_UNREACHABLE:  return "NAV_UNREACHABLE";
        case SM_EV_CMD_CALIB:        return "CMD_CALIB";
        case SM_EV_CMD_TELEOP:       return "CMD_TELEOP";
        case SM_EV_CMD_AUTO:         return "CMD_AUTO";
        default:                     return "?";
    }
}
