/**
  ******************************************************************************
  * @file    ramp.c
  * @brief   斜率限制
  ******************************************************************************
  */
#include "ramp.h"

#include <stddef.h>

float ramp_limit(float current, float target, float up_step, float down_step)
{
    float delta;

    if (up_step < 0.0f)
    {
        up_step = 0.0f;
    }
    if (down_step < 0.0f)
    {
        down_step = 0.0f;
    }

    delta = target - current;

    if (delta > 0.0f)
    {
        if (delta > up_step)
        {
            return current + up_step;
        }
        return target;
    }

    if (delta < 0.0f)
    {
        if ((-delta) > down_step)
        {
            return current - down_step;
        }
        return target;
    }

    return target;
}

void ramp_reset(ramp_t *r)
{
    if (r != NULL)
    {
        r->value  = 0.0f;
        r->primed = false;
    }
}

float ramp_update(ramp_t *r, float target, float up_step, float down_step)
{
    if (r == NULL)
    {
        return target;
    }

    if (!r->primed)
    {
        /* 首次对齐目标，避免上电时输出从 0 慢慢爬 */
        r->value  = target;
        r->primed = true;
        return r->value;
    }

    r->value = ramp_limit(r->value, target, up_step, down_step);
    return r->value;
}
