/**
  ******************************************************************************
  * @file    ballistics.c
  * @brief   弹道解算
  ******************************************************************************
  */
#include "ballistics.h"

#include <math.h>
#include <stddef.h>

bool ballistics_solve(const ballistics_cfg_t *cfg, float distance_m, float height_diff_m,
                      float *out_pitch_rad, float *out_flight_time_s)
{
    float v;
    float g;
    float d;
    float h;
    float a;
    float b;
    float c;
    float disc;
    float u;
    float theta;
    float t;

    if ((cfg == NULL) || (out_pitch_rad == NULL) || (out_flight_time_s == NULL))
    {
        return false;
    }

    v = cfg->bullet_speed_mps;
    g = cfg->gravity;
    d = distance_m;
    h = height_diff_m;

    if ((v <= 0.0f) || (g <= 0.0f) || (d <= 0.0f))
    {
        return false;
    }

    if ((!isfinite(v)) || (!isfinite(g)) || (!isfinite(d)) || (!isfinite(h)))
    {
        return false;
    }

    /* h = d·u − (g·d²/(2v²))·(1 + u²)
     * -> a·u² + b·u + c = 0
     *    a = g·d²/(2v²)
     *    b = −d
     *    c = h + g·d²/(2v²)                                        */
    a = g * d * d / (2.0f * v * v);
    b = -d;
    c = h + a;

    disc = (b * b) - (4.0f * a * c);

    if (disc < 0.0f)
    {
        return false;   /* 超出射程 */
    }

    /* 低伸弹道取较小的根 */
    u = (-b - sqrtf(disc)) / (2.0f * a);

    if (!isfinite(u))
    {
        return false;
    }

    theta = atanf(u);

    /* 飞行时间：t = d / (v·cosθ) */
    if (fabsf(cosf(theta)) < 1e-6f)
    {
        return false;
    }

    t = d / (v * cosf(theta));

    if ((!isfinite(theta)) || (!isfinite(t)) || (t <= 0.0f))
    {
        return false;
    }

    *out_pitch_rad      = theta;
    *out_flight_time_s  = t;

    return true;
}
