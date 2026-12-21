/**
  ******************************************************************************
  * @file    shoot.c
  * @brief   S3 发射链：M3508 ×2 速度 PI + M2006 拨弹速度 PI（纯逻辑）
  ******************************************************************************
  */
#include "shoot.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#include "ramp.h"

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

static bool setup_pid(pid_t *pid, float kp, float ki, float out_limit, float deadband)
{
    pid_cfg_t cfg;

    (void)memset(&cfg, 0, sizeof(cfg));
    cfg.kp             = kp;
    cfg.ki             = ki;
    cfg.kd             = 0.0f;
    cfg.out_min        = -out_limit;
    cfg.out_max        =  out_limit;
    cfg.integral_limit = out_limit;
    cfg.deadband       = deadband;
    cfg.dt             = SHOOT_DT_S;

    return pid_init(pid, &cfg);
}

static void zero_outputs(shoot_t *s)
{
    if (s == NULL)
    {
        return;
    }
    s->out_fric_l_a = 0.0f;
    s->out_fric_r_a = 0.0f;
    s->out_feed_a   = 0.0f;
}

void shoot_reset(shoot_t *s)
{
    motor_t *l;
    motor_t *r;
    motor_t *f;

    if (s == NULL)
    {
        return;
    }

    l = s->fric_l;
    r = s->fric_r;
    f = s->feed;

    (void)memset(s, 0, sizeof(*s));

    s->fric_l = l;
    s->fric_r = r;
    s->feed   = f;

    (void)setup_pid(&s->pid_l, SHOOT_FRIC_KP, SHOOT_FRIC_KI,
                    SHOOT_FRIC_CURRENT_MAX_A, SHOOT_FRIC_DEADBAND_RAD_S);
    (void)setup_pid(&s->pid_r, SHOOT_FRIC_KP, SHOOT_FRIC_KI,
                    SHOOT_FRIC_CURRENT_MAX_A, SHOOT_FRIC_DEADBAND_RAD_S);
    (void)setup_pid(&s->pid_feed, SHOOT_FEED_KP, SHOOT_FEED_KI,
                    SHOOT_FEED_CURRENT_MAX_A, SHOOT_FEED_DEADBAND_RAD_S);
}

void shoot_init(shoot_t *s, motor_t *fric_l, motor_t *fric_r, motor_t *feed)
{
    if (s == NULL)
    {
        return;
    }

    (void)memset(s, 0, sizeof(*s));
    s->fric_l = fric_l;
    s->fric_r = fric_r;
    s->feed   = feed;

    shoot_reset(s);
}

bool shoot_set_fric_target(shoot_t *s, float rad_s)
{
    if ((s == NULL) || (!isfinite(rad_s)))
    {
        return false;
    }
    /* 摩擦轮只允许正转（本工程正方向=弹丸向外） */
    if ((rad_s < 0.0f) || (rad_s > SHOOT_FRIC_VEL_MAX_RAD_S))
    {
        return false;
    }

    s->fric_target_rad_s = rad_s;
    return true;
}

bool shoot_set_feed_target(shoot_t *s, float rad_s)
{
    if ((s == NULL) || (!isfinite(rad_s)))
    {
        return false;
    }
    /* 拨弹只允许正转（送弹方向） */
    if ((rad_s < 0.0f) || (rad_s > SHOOT_FEED_VEL_MAX_RAD_S))
    {
        return false;
    }

    s->feed_target_rad_s = rad_s;
    return true;
}

void shoot_set_fire(shoot_t *s, bool on)
{
    if (s != NULL)
    {
        s->fire_request = on;
    }
}

bool shoot_fric_ready(const shoot_t *s)
{
    float ratio;
    float threshold;

    if ((s == NULL) || (s->fric_l == NULL) || (s->fric_r == NULL))
    {
        return false;
    }
    if (!(s->fric_target_rad_s >= SHOOT_FRIC_READY_MIN_RAD_S))
    {
        return false;
    }

    /* 已经在拨弹时用更低的保持门槛（回差），避免速度在边界上抖动导致拨弹通断 */
    ratio = s->feeding ? SHOOT_FRIC_READY_HOLD_RATIO : SHOOT_FRIC_READY_ENGAGE_RATIO;

    threshold = ratio * s->fric_target_rad_s;
    if (threshold < SHOOT_FRIC_READY_MIN_RAD_S)
    {
        threshold = SHOOT_FRIC_READY_MIN_RAD_S;
    }

    return (s->fric_l->state.vel_rad_s >= threshold) &&
           (s->fric_r->state.vel_rad_s >= threshold);
}

bool shoot_update(shoot_t *s)
{
    float vl;
    float vr;
    float vf;
    float out_l;
    float out_r;
    float out_f;
    bool  feed_on;

    if (s == NULL)
    {
        return false;
    }

    if ((s->fric_l == NULL) || (s->fric_r == NULL) || (s->feed == NULL))
    {
        zero_outputs(s);
        s->feeding = false;
        return false;
    }

    vl = s->fric_l->state.vel_rad_s;
    vr = s->fric_r->state.vel_rad_s;
    vf = s->feed->state.vel_rad_s;

    if ((!isfinite(vl)) || (!isfinite(vr)) || (!isfinite(vf)))
    {
        zero_outputs(s);
        s->feeding = false;
        return false;
    }

    /* --- 摩擦轮目标斜坡（每拍最多变化 accel*dt） ------------------------- */
    {
        const float step = SHOOT_FRIC_ACCEL_RAD_S2 * SHOOT_DT_S;
        s->fric_ramp_rad_s = ramp_limit(s->fric_ramp_rad_s, s->fric_target_rad_s,
                                        step, step);
        s->fric_ramp_rad_s = clampf(s->fric_ramp_rad_s, 0.0f,
                                    SHOOT_FRIC_VEL_MAX_RAD_S);
    }

    out_l = pid_update(&s->pid_l, s->fric_ramp_rad_s, vl);
    out_r = pid_update(&s->pid_r, s->fric_ramp_rad_s, vr);

    if (pid_fault(&s->pid_l) || pid_fault(&s->pid_r))
    {
        zero_outputs(s);
        s->feeding = false;
        return false;
    }

    /* --- 拨弹互锁 + 速度 PI ---------------------------------------------- */
    feed_on = s->fire_request && shoot_fric_ready(s);
    s->feeding = feed_on;

    if (feed_on)
    {
        const float step = SHOOT_FEED_ACCEL_RAD_S2 * SHOOT_DT_S;
        s->feed_ramp_rad_s = ramp_limit(s->feed_ramp_rad_s, s->feed_target_rad_s,
                                        step, step);
        s->feed_ramp_rad_s = clampf(s->feed_ramp_rad_s, 0.0f,
                                    SHOOT_FEED_VEL_MAX_RAD_S);

        out_f = pid_update(&s->pid_feed, s->feed_ramp_rad_s, vf);

        if (pid_fault(&s->pid_feed))
        {
            zero_outputs(s);
            s->feeding = false;
            return false;
        }
    }
    else
    {
        /* 不拨弹或摩擦轮未就绪：拨弹输出为 0（自由滑行），清积分避免下次突跳 */
        s->feed_ramp_rad_s = 0.0f;
        pid_reset(&s->pid_feed);
        out_f = 0.0f;
    }

    /* --- 输出限幅 + 有限值检查 ------------------------------------------- */
    out_l = clampf(out_l, -SHOOT_FRIC_CURRENT_MAX_A, SHOOT_FRIC_CURRENT_MAX_A);
    out_r = clampf(out_r, -SHOOT_FRIC_CURRENT_MAX_A, SHOOT_FRIC_CURRENT_MAX_A);
    out_f = clampf(out_f, -SHOOT_FEED_CURRENT_MAX_A, SHOOT_FEED_CURRENT_MAX_A);

    if ((!isfinite(out_l)) || (!isfinite(out_r)) || (!isfinite(out_f)))
    {
        zero_outputs(s);
        s->feeding = false;
        return false;
    }

    s->out_fric_l_a = out_l;
    s->out_fric_r_a = out_r;
    s->out_feed_a   = out_f;
    return true;
}
