/**
  ******************************************************************************
  * @file    sm_core.c
  * @brief   表驱动状态机引擎
  ******************************************************************************
  */
#include "sm_core.h"

#include <stddef.h>

static const sm_state_def_t *sm_find_state(const sm_def_t *def, sm_state_t s)
{
    uint16_t i;

    if (def == NULL)
    {
        return NULL;
    }

    for (i = 0U; i < def->state_count; i++)
    {
        if (def->states[i].state == s)
        {
            return &def->states[i];
        }
    }

    return NULL;
}

/* 执行一次迁移：更新状态、调用进入动作 */
static void sm_enter(sm_machine_t *m, sm_state_t to, uint32_t now_ms, void *ctx)
{
    const sm_state_def_t *sd;

    m->current        = to;
    m->entered_at_ms  = now_ms;
    m->transition_count++;

    sd = sm_find_state(m->def, to);
    if ((sd != NULL) && (sd->on_enter != NULL))
    {
        sd->on_enter(m, ctx);
    }
}

void sm_init(sm_machine_t *m, const sm_def_t *def, sm_state_t initial, uint32_t now_ms)
{
    if (m == NULL)
    {
        return;
    }

    m->def              = def;
    m->current          = initial;
    m->entered_at_ms    = now_ms;
    m->transition_count = 0U;
    m->rejected_count   = 0U;
}

bool sm_dispatch(sm_machine_t *m, sm_event_t event, uint32_t now_ms, void *ctx)
{
    uint16_t i;
    const sm_trans_def_t *t;
    bool guard_blocked = false;

    if ((m == NULL) || (m->def == NULL))
    {
        return false;
    }

    /* 顺序匹配，第一个满足的生效 —— 安全类迁移请写在表的最前面 */
    for (i = 0U; i < m->def->trans_count; i++)
    {
        t = &m->def->trans[i];

        if (t->event != event)
        {
            continue;
        }

        if ((t->from != m->current) && (t->from != SM_STATE_ANY))
        {
            continue;
        }

        if ((t->guard != NULL) && (!t->guard(m, ctx)))
        {
            /* 事件对上了但守卫拦下：记一笔，继续找后面的规则 */
            guard_blocked = true;
            continue;
        }

        /* 目标状态必须存在，否则表写错了，宁可不动 */
        if (sm_find_state(m->def, t->to) == NULL)
        {
            continue;
        }

        sm_enter(m, t->to, now_ms, ctx);
        return true;
    }

    if (guard_blocked)
    {
        m->rejected_count++;
    }

    return false;
}

bool sm_tick_timeout(sm_machine_t *m, uint32_t now_ms, void *ctx)
{
    const sm_state_def_t *sd;
    uint32_t elapsed;

    if ((m == NULL) || (m->def == NULL))
    {
        return false;
    }

    sd = sm_find_state(m->def, m->current);
    if ((sd == NULL) || (sd->timeout_ms == 0U) || (sd->on_timeout == SM_STATE_NONE))
    {
        return false;
    }

    /* 无符号相减，天然处理 32 位回绕 */
    elapsed = now_ms - m->entered_at_ms;
    if (elapsed < sd->timeout_ms)
    {
        return false;
    }

    if (sm_find_state(m->def, sd->on_timeout) == NULL)
    {
        return false;
    }

    sm_enter(m, sd->on_timeout, now_ms, ctx);
    return true;
}

sm_state_t sm_state(const sm_machine_t *m)
{
    return (m == NULL) ? SM_STATE_NONE : m->current;
}

const char *sm_state_name(const sm_machine_t *m)
{
    const sm_state_def_t *sd;

    if (m == NULL)
    {
        return "?";
    }

    sd = sm_find_state(m->def, m->current);
    return ((sd != NULL) && (sd->name != NULL)) ? sd->name : "?";
}

uint32_t sm_time_in_state(const sm_machine_t *m, uint32_t now_ms)
{
    return (m == NULL) ? 0U : (now_ms - m->entered_at_ms);
}

bool sm_force(sm_machine_t *m, sm_state_t to, uint32_t now_ms, void *ctx)
{
    if ((m == NULL) || (sm_find_state(m->def, to) == NULL))
    {
        return false;
    }

    sm_enter(m, to, now_ms, ctx);
    return true;
}
