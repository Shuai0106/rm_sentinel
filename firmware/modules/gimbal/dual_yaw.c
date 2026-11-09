/**
  ******************************************************************************
  * @file    dual_yaw.c
  * @brief   串联双 YAW 分配
  *
  * 分配流程：
  *   1. 大 YAW 低通跟随目标（承担低频、大行程）
  *   2. 大 YAW 夹到软限位
  *   3. 小 YAW = 目标 - 大 YAW（承担高频、剩余角度）
  *   4. 小 YAW 触限时，把超出部分**推回大 YAW**并重新夹限
  *   5. 若两者都到限，判为不可达
  ******************************************************************************
  */
#include "dual_yaw.h"

#include <math.h>
#include <stddef.h>

#define DUAL_YAW_EPS    1e-3f

static bool cfg_valid(const dual_yaw_cfg_t *c)
{
    if (c == NULL)
    {
        return false;
    }
    if ((c->big_max_deg <= c->big_min_deg) || (c->small_max_deg <= c->small_min_deg))
    {
        return false;
    }
    if ((c->big_cutoff_hz <= 0.0f) || (c->dt_s <= 0.0f))
    {
        return false;
    }
    return true;
}

static float clampf(float v, float lo, float hi)
{
    if (v < lo)
    {
        return lo;
    }
    if (v > hi)
    {
        return hi;
    }
    return v;
}

bool dual_yaw_init(dual_yaw_t *y, const dual_yaw_cfg_t *cfg)
{
    if ((y == NULL) || (!cfg_valid(cfg)))
    {
        return false;
    }

    y->cfg                = *cfg;
    y->big_zero_valid     = true;
    y->primed             = false;
    y->redistribute_count = 0U;
    y->infeasible_count   = 0U;

    if (!lpf_init(&y->big_lpf, cfg->big_cutoff_hz, 1.0f / cfg->dt_s))
    {
        return false;
    }

    return true;
}

void dual_yaw_reset(dual_yaw_t *y)
{
    if (y == NULL)
    {
        return;
    }

    lpf_reset(&y->big_lpf);
    y->primed = false;
}

void dual_yaw_set_big_zero_valid(dual_yaw_t *y, bool valid)
{
    if (y != NULL)
    {
        y->big_zero_valid = valid;
    }
}

bool dual_yaw_update(dual_yaw_t *y, float target_deg,
                     float big_meas_deg, float small_meas_deg,
                     float *out_big_deg, float *out_small_deg)
{
    float big;
    float small;
    bool  feasible = true;

    (void)big_meas_deg;
    (void)small_meas_deg;

    if ((y == NULL) || (out_big_deg == NULL) || (out_small_deg == NULL))
    {
        return false;
    }

    /* 零位不可信：绝对不允许出力，否则云台会打到底 */
    if (!y->big_zero_valid)
    {
        *out_big_deg   = 0.0f;
        *out_small_deg = 0.0f;
        return false;
    }

    if ((!isfinite(target_deg)) || (!cfg_valid(&y->cfg)))
    {
        *out_big_deg   = 0.0f;
        *out_small_deg = 0.0f;
        return false;
    }

    /* --- 1. 大 YAW 低频跟随 ------------------------------------------ */
    big = lpf_update(&y->big_lpf, target_deg);

    /* 首拍 lpf 直接取输入，等价于 big = target */
    if (!y->primed)
    {
        y->primed = true;
    }

    /* --- 2. 大 YAW 夹到软限位 ---------------------------------------- */
    big = clampf(big, y->cfg.big_min_deg, y->cfg.big_max_deg);

    /* --- 3. 小 YAW 承担剩余 ------------------------------------------ */
    small = target_deg - big;

    /* --- 4. 小 YAW 触限 -> 推回大 YAW --------------------------------- */
    if (small > y->cfg.small_max_deg)
    {
        big += (small - y->cfg.small_max_deg);
        big    = clampf(big, y->cfg.big_min_deg, y->cfg.big_max_deg);
        small  = target_deg - big;
        y->redistribute_count++;
    }
    else if (small < y->cfg.small_min_deg)
    {
        big += (small - y->cfg.small_min_deg);
        big    = clampf(big, y->cfg.big_min_deg, y->cfg.big_max_deg);
        small  = target_deg - big;
        y->redistribute_count++;
    }

    /* --- 5. 判可达 ---------------------------------------------------- */
    if ((small > (y->cfg.small_max_deg + DUAL_YAW_EPS)) ||
        (small < (y->cfg.small_min_deg - DUAL_YAW_EPS)))
    {
        feasible = false;
        y->infeasible_count++;
        small = clampf(small, y->cfg.small_min_deg, y->cfg.small_max_deg);
    }

    *out_big_deg   = big;
    *out_small_deg = small;

    return feasible;
}
