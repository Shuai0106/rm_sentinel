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
    if (s == NULL)
    {
        return;
    }

    s->fire_request = on;
    s->burst_active = false;
    s->burst_left = 0U;
    s->burst_has_started = false;
    s->step_active = false;
    s->jam_reverse_active = false;
    s->jam_retries_left = 0U;
    s->step_forward_target_rad = 0.0f;
    s->cont_recover_active = false;
    s->cont_recover_target_rad = 0.0f;
    s->cont_jam_retries_left = on ? (uint8_t)SHOOT_FEED_JAM_RETRIES : 0U;
    s->cont_recovered_at_ms = 0U;
    s->feed_ramp_rad_s = 0.0f;
    pid_reset(&s->pid_feed);
    s->manual_current_active = false;
    s->manual_current_a = 0.0f;

    if (!on)
    {
        s->feeding = false;
    }
}

bool shoot_schedule_burst(shoot_t *s, uint16_t count, uint32_t interval_ms)
{
    if ((s == NULL) || (count == 0U) || (count > SHOOT_BURST_MAX) ||
        (interval_ms > SHOOT_BURST_MAX_INTERVAL_MS))
    {
        return false;
    }

    s->burst_active       = true;
    s->burst_left         = count;
    s->burst_interval_ms  = interval_ms;
    s->burst_has_started  = false;
    s->last_step_start_ms = 0U;
    s->step_active        = false;
    s->step_target_rad    = 0.0f;
    s->jam_reverse_active = false;
    s->step_forward_target_rad = 0.0f;
    s->jam_retries_left   = 0U;
    s->cont_recover_active = false;
    s->cont_recover_target_rad = 0.0f;
    s->cont_jam_retries_left = 0U;
    s->fire_request       = true;
    s->feed_ramp_rad_s    = 0.0f;
    s->manual_current_active = false;
    s->manual_current_a   = 0.0f;
    pid_reset(&s->pid_feed);
    return true;
}

bool shoot_set_manual_current(shoot_t *s, float amps)
{
    if ((s == NULL) || (!isfinite(amps)))
    {
        return false;
    }
    if (fabsf(amps) > SHOOT_FEED_CURRENT_MAX_A)
    {
        return false;
    }

    s->manual_current_active = (fabsf(amps) > 0.0f);
    s->manual_current_a = amps;

    if (s->manual_current_active)
    {
        /* 开环调试时取消连续/单发/连发，避免互相打架 */
        s->fire_request = false;
        s->burst_active = false;
        s->burst_left = 0U;
        s->burst_has_started = false;
        s->step_active = false;
        s->jam_reverse_active = false;
        s->cont_recover_active = false;
        s->cont_jam_retries_left = 0U;
        s->feeding = false;
        s->feed_ramp_rad_s = 0.0f;
        pid_reset(&s->pid_feed);
    }

    return true;
}

bool shoot_try_jam_recover(shoot_t *s)
{
    if ((s == NULL) || (s->feed == NULL) || s->manual_current_active)
    {
        return false;
    }

    if (s->burst_active)
    {
        if ((!s->step_active) || s->jam_reverse_active || (s->jam_retries_left == 0U))
        {
            return false;
        }
        s->jam_retries_left--;
        s->jam_reverse_active = true;
        s->step_target_rad = s->feed->state.pos_rad - SHOOT_FEED_JAM_BACK_RAD;
        return true;
    }

    /* 连续速度模式（fire on / go）：卡住后先按位置反转一个槽，再恢复速度环 */
    if ((!s->feeding) || s->cont_recover_active || (s->cont_jam_retries_left == 0U))
    {
        return false;
    }
    s->cont_jam_retries_left--;
    s->cont_recover_active = true;
    s->cont_recover_target_rad = s->feed->state.pos_rad - SHOOT_FEED_JAM_BACK_RAD;
    s->feed_ramp_rad_s = 0.0f;
    pid_reset(&s->pid_feed);
    return true;
}

/** 位置步进的直接电流控制（前进/反转对称，按制动距离提前刹车）；到位判断由调用方做 */
static float step_position_current(float err, float vf)
{
    const float tol = SHOOT_FEED_STEP_TOL_RAD;
    const float decel = SHOOT_FEED_STEP_DECEL_RAD_S2;

    if (err > tol)
    {
        float brake_dist = (vf * vf) / (2.0f * decel);

        if ((vf > 0.0f) && (brake_dist >= (err - tol)))
        {
            return -SHOOT_FEED_STEP_BRAKE_A;
        }
        return SHOOT_FEED_STEP_DRIVE_A;
    }
    if (err < -tol)
    {
        float dist = (-err) - tol;

        if (vf < 0.0f)
        {
            float brake_dist = (vf * vf) / (2.0f * decel);

            if (brake_dist >= dist)
            {
                return SHOOT_FEED_STEP_BRAKE_A;
            }
            return -SHOOT_FEED_STEP_DRIVE_A;
        }
        return -SHOOT_FEED_STEP_DRIVE_A;
    }
    if (vf > 0.0f)
    {
        return -SHOOT_FEED_STEP_BRAKE_A;
    }
    if (vf < 0.0f)
    {
        return SHOOT_FEED_STEP_BRAKE_A;
    }
    return 0.0f;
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

bool shoot_update(shoot_t *s, uint32_t now_ms)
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

    /* --- 拨弹：手动开环 / 单发连发位置步进 / 连续速度 PI --------------- */
    if (s->manual_current_active)
    {
        /* feedc A：只用于摸 M2006 的启动电流/转速，取消 fire/单发/连发 */
        s->feeding = false;
        s->feed_ramp_rad_s = 0.0f;
        pid_reset(&s->pid_feed);
        out_f = s->manual_current_a;
    }
    else
    {
        feed_on = s->fire_request && shoot_fric_ready(s);
        s->feeding = feed_on;

        if (!feed_on)
        {
            /* 不拨弹或摩擦轮未就绪：拨弹输出为 0（自由滑行），清积分避免下次突跳。
             * 单发/连发序列保留：摩擦轮就绪后继续。 */
            s->feed_ramp_rad_s = 0.0f;
            pid_reset(&s->pid_feed);
            out_f = 0.0f;
        }
        else if (s->burst_active)
        {
            /* 单发 / 连发：每颗按拨盘输出轴位置前进 45°（8 槽）
             * 直接给电流：驱动/反向刹车按位置误差和制动距离切换，不用速度 PI，
             * 避免积分饱和。 */
            if (!s->step_active)
            {
                bool due = (!s->burst_has_started) ||
                           ((uint32_t)(now_ms - s->last_step_start_ms) >= s->burst_interval_ms);

                if ((s->burst_left > 0U) && due)
                {
                    s->step_target_rad = s->feed->state.pos_rad + SHOOT_FEED_STEP_RAD;
                    s->step_active = true;
                    s->burst_has_started = true;
                    s->last_step_start_ms = now_ms;
                    s->burst_left--;
                    s->step_forward_target_rad = s->step_target_rad;
                    s->jam_reverse_active = false;
                    s->jam_retries_left = (uint8_t)SHOOT_FEED_JAM_RETRIES;
                    s->feed_ramp_rad_s = 0.0f;
                    pid_reset(&s->pid_feed);
                }
            }

            if (s->step_active)
            {
                float err = s->step_target_rad - s->feed->state.pos_rad;

                if ((fabsf(err) <= SHOOT_FEED_STEP_TOL_RAD) &&
                    (fabsf(vf) < SHOOT_FEED_STEP_DONE_VEL_RAD_S))
                {
                    /* 到位且基本停稳：结束这一颗 */
                    s->feed_ramp_rad_s = 0.0f;
                    pid_reset(&s->pid_feed);
                    out_f = 0.0f;

                    if (s->jam_reverse_active)
                    {
                        /* 自动反转退卡到位：回到这颗原来的前进目标，继续拨 */
                        s->jam_reverse_active = false;
                        s->step_target_rad = s->step_forward_target_rad;
                    }
                    else
                    {
                        s->step_active = false;
                    }
                }
                else
                {
                    out_f = step_position_current(err, vf);
                    s->feed_ramp_rad_s = 0.0f;
                }
            }
            else
            {
                s->feed_ramp_rad_s = 0.0f;
                out_f = 0.0f;
            }

            if ((s->burst_left == 0U) && (!s->step_active))
            {
                /* 全部发完：结束序列，摩擦轮继续按 f 目标转 */
                s->burst_active = false;
                s->fire_request = false;
                s->feeding = false;
            }
        }
        else
        {
            if (s->cont_recover_active)
            {
                /* 连续拨弹卡住：与单发相同的反转位置控制，退回一个槽 */
                float err = s->cont_recover_target_rad - s->feed->state.pos_rad;

                if ((fabsf(err) <= SHOOT_FEED_STEP_TOL_RAD) &&
                    (fabsf(vf) < SHOOT_FEED_STEP_DONE_VEL_RAD_S))
                {
                    s->cont_recover_active = false;
                    s->cont_recovered_at_ms = now_ms;
                    s->feed_ramp_rad_s = 0.0f;
                    pid_reset(&s->pid_feed);
                    out_f = 0.0f;
                }
                else
                {
                    out_f = step_position_current(err, vf);
                    s->feed_ramp_rad_s = 0.0f;
                    pid_reset(&s->pid_feed);
                }
            }
            else
            {
                /* 连续模式：成功恢复并稳定运行 1 s 后，重试预算恢复。
                 * 这样一场比赛里不会因为累计 2 次卡顿就用完；连续卡顿仍会在 2 次后 TRIP。 */
                if ((s->cont_jam_retries_left < (uint8_t)SHOOT_FEED_JAM_RETRIES) &&
                    ((uint32_t)(now_ms - s->cont_recovered_at_ms) >= SHOOT_FEED_JAM_RESET_MS))
                {
                    s->cont_jam_retries_left = (uint8_t)SHOOT_FEED_JAM_RETRIES;
                }

                /* 连续拨弹：速度斜坡 + 速度 PI（go / fire on；与单发步进分开） */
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
        }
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
