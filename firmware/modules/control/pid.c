/**
  ******************************************************************************
  * @file    pid.c
  * @brief   位置式 PID
  ******************************************************************************
  */
#include "pid.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

static bool cfg_valid(const pid_cfg_t *c)
{
    if (c == NULL)
    {
        return false;
    }
    if ((c->dt <= 0.0f) || (!isfinite(c->dt)))
    {
        return false;
    }
    if ((c->out_max < c->out_min) || (!isfinite(c->out_max)) || (!isfinite(c->out_min)))
    {
        return false;
    }
    if ((!isfinite(c->kp)) || (!isfinite(c->ki)) || (!isfinite(c->kd)))
    {
        return false;
    }
    return true;
}

bool pid_init(pid_t *pid, const pid_cfg_t *cfg)
{
    if (pid == NULL)
    {
        return false;
    }

    if (!cfg_valid(cfg))
    {
        (void)memset(pid, 0, sizeof(*pid));
        return false;
    }

    pid->cfg          = *cfg;
    pid->integral     = 0.0f;
    pid->prev_measure = 0.0f;
    pid->out          = 0.0f;
    pid->primed       = false;
    pid->fault        = false;
    pid->fault_count  = 0U;

    return true;
}

void pid_reset(pid_t *pid)
{
    if (pid == NULL)
    {
        return;
    }

    pid->integral     = 0.0f;
    pid->prev_measure = 0.0f;
    pid->out          = 0.0f;
    pid->primed       = false;
    pid->fault        = false;
}

bool pid_fault(const pid_t *pid)
{
    return (pid != NULL) && (pid->fault);
}

float pid_update(pid_t *pid, float setpoint, float measure)
{
    float err;
    float p_term;
    float d_term;
    float out;
    bool  saturated_high;
    bool  saturated_low;

    if (pid == NULL)
    {
        return 0.0f;
    }

    if (!cfg_valid(&pid->cfg))
    {
        return 0.0f;
    }

    /* --- 已锁存的故障：必须由上层 pid_reset() 才能恢复 ----------------
     * 算出过 NaN 说明上游数据已经坏了，这里不能自己悄悄恢复，
     * 否则「偶发 NaN + 自动恢复」会让云台抽一下又不留痕迹。 */
    if (pid->fault)
    {
        return 0.0f;
    }

    /* --- 输入合法性 ------------------------------------------------- */
    if ((!isfinite(setpoint)) || (!isfinite(measure)))
    {
        pid->fault = true;
        pid->fault_count++;
        pid->integral = 0.0f;
        pid->out      = 0.0f;
        return 0.0f;
    }

    err = setpoint - measure;

    if ((pid->cfg.deadband > 0.0f) && (fabsf(err) < pid->cfg.deadband))
    {
        err = 0.0f;
    }

    /* --- 比例 ------------------------------------------------------- */
    p_term = pid->cfg.kp * err;

    /* --- 微分作用于测量值，避免目标阶跃的微分冲击 ------------------- */
    if (!pid->primed)
    {
        d_term        = 0.0f;
        pid->primed   = true;
        pid->prev_measure = measure;
    }
    else
    {
        d_term = -pid->cfg.kd * (measure - pid->prev_measure) / pid->cfg.dt;
        pid->prev_measure = measure;
    }

    /* --- 积分：先判断是否已饱和且误差同向 --------------------------- */
    out            = p_term + pid->integral + d_term;
    saturated_high = (out >= pid->cfg.out_max);
    saturated_low  = (out <= pid->cfg.out_min);

    if (!((saturated_high && (err > 0.0f)) || (saturated_low && (err < 0.0f))))
    {
        pid->integral += pid->cfg.ki * err * pid->cfg.dt;

        if (pid->cfg.integral_limit > 0.0f)
        {
            if (pid->integral > pid->cfg.integral_limit)
            {
                pid->integral = pid->cfg.integral_limit;
            }
            else if (pid->integral < -pid->cfg.integral_limit)
            {
                pid->integral = -pid->cfg.integral_limit;
            }
        }
    }

    /* --- 求和 + 限幅 ------------------------------------------------ */
    out = p_term + pid->integral + d_term;

    if (out > pid->cfg.out_max)
    {
        out = pid->cfg.out_max;
    }
    else if (out < pid->cfg.out_min)
    {
        out = pid->cfg.out_min;
    }

    /* --- 输出合法性 -------------------------------------------------- */
    if (!isfinite(out))
    {
        pid->fault = true;
        pid->fault_count++;
        pid->integral = 0.0f;
        pid->out      = 0.0f;
        return 0.0f;
    }

    pid->out = out;
    return out;
}
