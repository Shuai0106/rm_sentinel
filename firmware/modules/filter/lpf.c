/**
  ******************************************************************************
  * @file    lpf.c
  * @brief   一阶低通滤波器
  ******************************************************************************
  */
#include "lpf.h"

#include <stddef.h>

/* 自己定义 PI，不依赖 M_PI（某些编译环境不提供） */
#define LPF_PI  3.14159265358979f

bool lpf_init(lpf_t *f, float cutoff_hz, float sample_hz)
{
    float tau;
    float dt;

    if (f == NULL)
    {
        return false;
    }

    f->value  = 0.0f;
    f->primed = false;
    f->alpha  = 1.0f;

    if ((cutoff_hz <= 0.0f) || (sample_hz <= 0.0f))
    {
        return false;
    }

    dt  = 1.0f / sample_hz;
    tau = 1.0f / (2.0f * LPF_PI * cutoff_hz);

    /* alpha = dt / (tau + dt) */
    f->alpha = dt / (tau + dt);

    if (f->alpha > 1.0f)
    {
        f->alpha = 1.0f;
    }
    if (f->alpha < 0.0f)
    {
        f->alpha = 0.0f;
    }

    return true;
}

void lpf_reset(lpf_t *f)
{
    if (f != NULL)
    {
        f->value  = 0.0f;
        f->primed = false;
    }
}

float lpf_update(lpf_t *f, float x)
{
    if (f == NULL)
    {
        return x;
    }

    if (!f->primed)
    {
        f->value  = x;
        f->primed = true;
        return f->value;
    }

    f->value += f->alpha * (x - f->value);
    return f->value;
}
