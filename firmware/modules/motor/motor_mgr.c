/**
  ******************************************************************************
  * @file    motor_mgr.c
  * @brief   电机注册表与反馈分发
  ******************************************************************************
  */
#include "motor_mgr.h"

#include <stddef.h>

static motor_t *s_motors[MOTOR_MGR_MAX];
static uint16_t s_count = 0U;

void motor_mgr_init(void)
{
    uint16_t i;

    for (i = 0U; i < MOTOR_MGR_MAX; i++)
    {
        s_motors[i] = NULL;
    }
    s_count = 0U;
}

bool motor_mgr_register(motor_t *m)
{
    uint16_t i;

    if (m == NULL)
    {
        return false;
    }
    if (m->ops == NULL)
    {
        return false;
    }
    if (s_count >= MOTOR_MGR_MAX)
    {
        return false;
    }

    /* 允许同一个反馈 ID 在不同总线上各出现一次；同一总线上必须唯一 */
    for (i = 0U; i < s_count; i++)
    {
        if ((s_motors[i] != NULL) &&
            (s_motors[i]->can_bus == m->can_bus) &&
            (s_motors[i]->fb_id == m->fb_id))
        {
            return false;
        }
    }

    s_motors[s_count] = m;
    s_count++;
    return true;
}

motor_t *motor_mgr_find(uint8_t can_bus, uint16_t fb_id)
{
    uint16_t i;

    for (i = 0U; i < s_count; i++)
    {
        if ((s_motors[i] != NULL) &&
            (s_motors[i]->can_bus == can_bus) &&
            (s_motors[i]->fb_id == fb_id))
        {
            return s_motors[i];
        }
    }

    return NULL;
}

bool motor_mgr_dispatch(uint8_t can_bus, uint16_t fb_id,
                        const uint8_t *data, uint8_t len, uint32_t now_ms)
{
    motor_t *m;

    if (data == NULL)
    {
        return false;
    }

    m = motor_mgr_find(can_bus, fb_id);
    if (m == NULL)
    {
        return false;
    }

    if (m->ops->on_feedback == NULL)
    {
        return false;
    }

    m->ops->on_feedback(m, data, len, now_ms);

    m->state.rx_count++;
    m->state.last_rx_ms = now_ms;
    m->state.primed     = true;
    m->state.online     = true;

    return true;
}

void motor_mgr_tick(uint32_t now_ms)
{
    uint16_t i;

    for (i = 0U; i < s_count; i++)
    {
        if (s_motors[i] != NULL)
        {
            motor_update(s_motors[i], now_ms);
        }
    }
}

uint16_t motor_mgr_count(void)
{
    return s_count;
}

motor_t *motor_mgr_at(uint16_t index)
{
    if (index >= s_count)
    {
        return NULL;
    }
    return s_motors[index];
}

uint16_t motor_mgr_offline_count(void)
{
    uint16_t i;
    uint16_t n = 0U;

    for (i = 0U; i < s_count; i++)
    {
        if ((s_motors[i] != NULL) &&
            s_motors[i]->state.primed &&
            (!s_motors[i]->state.online))
        {
            n++;
        }
    }

    return n;
}
