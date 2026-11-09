/**
  ******************************************************************************
  * @file    power_model.c
  * @brief   底盘功率估计与限幅
  ******************************************************************************
  */
#include "power_model.h"

#include <math.h>
#include <stddef.h>

/**
 * 旧车标定系数（`power_control.c`）：
 *   k1 = 1.23e-07
 *   k2 = 1.453e-07
 *   kt = 1.99688994e-6   (20/16384)*(0.3)*(187/3591)/9.55
 *   constant = 4.081
 */
const power_model_t POWER_MODEL_LEGACY =
{
    1.23e-07f,
    1.453e-07f,
    1.99688994e-06f,
    4.081f,
};

float power_model_power(const power_model_t *m, float current, float rpm)
{
    if ((m == NULL) || (!isfinite(current)) || (!isfinite(rpm)))
    {
        return 0.0f;
    }

    return (m->k1 * current * current)
         + (m->k2 * rpm * rpm)
         + (m->kt * current * rpm)
         + m->constant;
}

bool power_model_current(const power_model_t *m, float rpm, float target_power,
                         bool positive, float *out_current)
{
    float a;
    float b;
    float c;
    float disc;
    float root;
    float r1;
    float r2;
    float cur;

    if ((m == NULL) || (out_current == NULL))
    {
        return false;
    }

    if ((!isfinite(rpm)) || (!isfinite(target_power)))
    {
        return false;
    }

    /* a·I² + b·I + c = 0 */
    a = m->k1;
    b = m->kt * rpm;
    c = (m->k2 * rpm * rpm) + m->constant - target_power;

    if (a <= 0.0f)
    {
        return false;
    }

    disc = (b * b) - (4.0f * a * c);

    if (disc < 0.0f)
    {
        /* 该功率在此转速下不可达 */
        return false;
    }

    root = sqrtf(disc);

    r1 = (-b + root) / (2.0f * a);
    r2 = (-b - root) / (2.0f * a);

    /* 二次方程有两个根，必须挑符合方向的那个，并校验符号。
     * 只按「正电流取 +√」是错的：当交叉项 b 较大时，+√ 那个根会是负的。 */
    cur = positive ? ((r1 > r2) ? r1 : r2)
                   : ((r1 < r2) ? r1 : r2);

    if (!isfinite(cur))
    {
        return false;
    }

    if (positive && (cur <= 0.0f))
    {
        return false;
    }
    if ((!positive) && (cur >= 0.0f))
    {
        return false;
    }

    *out_current = cur;
    return true;
}

float power_model_limit(const power_model_t *m, float *currents, const float *rpms,
                        uint8_t n, float budget)
{
    float total = 0.0f;
    float scale;
    uint8_t i;

    if ((m == NULL) || (currents == NULL) || (rpms == NULL) || (n == 0U))
    {
        return 1.0f;
    }

    if ((!isfinite(budget)) || (budget <= 0.0f))
    {
        return 1.0f;
    }

    /* 先算总功率；负功率（反拖回馈）不计入 */
    for (i = 0U; i < n; i++)
    {
        float p = power_model_power(m, currents[i], rpms[i]);

        if (p > 0.0f)
        {
            total += p;
        }
    }

    if ((total <= budget) || (total <= 0.0f))
    {
        return 1.0f;
    }

    scale = budget / total;

    for (i = 0U; i < n; i++)
    {
        float orig = currents[i];
        float p    = power_model_power(m, orig, rpms[i]);
        float target;
        float cur;

        if ((p <= 0.0f) || (orig == 0.0f))
        {
            continue;
        }

        /* 按比例缩放该电机的功率，再反解电流 */
        target = p * scale;

        if (power_model_current(m, rpms[i], target, (orig > 0.0f), &cur))
        {
            currents[i] = cur;
        }
        else
        {
            /* 解不出来就保守置 0，绝不放任超功率 */
            currents[i] = 0.0f;
        }
    }

    return scale;
}
