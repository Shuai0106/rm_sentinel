/**
  ******************************************************************************
  * @file    motor.c
  * @brief   电机统一接口的实现（不含任何厂商细节）
  ******************************************************************************
  */
#include "motor.h"

#include <math.h>
#include <stddef.h>

/** 默认链路超时：3 个控制周期（1 kHz 下 3 ms 太紧，按反馈 1 kHz 取 50 ms 更稳） */
#define MOTOR_DEFAULT_TIMEOUT_MS    50U

static bool cfg_valid(const motor_t *m)
{
    if (m == NULL)
    {
        return false;
    }
    if (m->ops == NULL)
    {
        return false;
    }
    if ((m->dir != 1.0f) && (m->dir != -1.0f))
    {
        return false;
    }
    if ((!isfinite(m->gear_ratio)) || (m->gear_ratio == 0.0f))
    {
        return false;
    }
    if ((!isfinite(m->limit_min)) || (!isfinite(m->limit_max)))
    {
        return false;
    }
    if (m->limit_min >= m->limit_max)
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

void motor_init_defaults(motor_t *m, const char *name, motor_kind_t kind,
                         uint8_t can_bus, uint16_t ctrl_id, uint16_t fb_id,
                         float gear_ratio, float dir)
{
    if (m == NULL)
    {
        return;
    }

    m->name        = (name != NULL) ? name : "?";
    m->kind        = kind;
    m->mode        = MOTOR_MODE_OFF;
    m->can_bus     = can_bus;
    m->ctrl_id     = ctrl_id;
    m->fb_id       = fb_id;
    m->gear_ratio  = (isfinite(gear_ratio) && (gear_ratio > 0.0f)) ? gear_ratio : 1.0f;
    m->dir         = (dir < 0.0f) ? -1.0f : 1.0f;
    m->limit_min   = -1.0f;
    m->limit_max   = 1.0f;
    m->timeout_ms  = MOTOR_DEFAULT_TIMEOUT_MS;
    m->ops         = NULL;
    m->cmd         = 0.0f;
    m->dr_ff_speed_rpm = 0.0f;
    m->mit_vel_rad_s = 0.0f;
    m->mit_kp        = 0.0f;
    m->mit_kd        = 0.0f;
    m->mit_torque_nm = 0.0f;

    motor_reset_state(m);
}

void motor_reset_state(motor_t *m)
{
    if (m == NULL)
    {
        return;
    }

    m->state.pos_rad    = 0.0f;
    m->state.vel_rad_s  = 0.0f;
    m->state.torque_nm  = 0.0f;
    m->state.current_a  = 0.0f;
    m->state.temp_c     = 0.0f;
    m->state.error_code = 0U;
    m->state.raw_pos    = 0;
    m->state.last_rx_ms = 0U;
    m->state.rx_count   = 0U;
    m->state.rx_err     = 0U;
    m->state.primed     = false;
    m->state.online     = false;
    m->state.angle_init = false;
}

bool motor_set(motor_t *m, float target)
{
    float limited;

    if (!cfg_valid(m))
    {
        return false;
    }

    if (!isfinite(target))
    {
        return false;
    }

    if (m->mode == MOTOR_MODE_OFF)
    {
        /* 未配置模式时不下发，避免拿错误的单位去驱动电机 */
        return false;
    }

    limited = clampf(target, m->limit_min, m->limit_max);

    return m->ops->set_output(m, limited);
}

bool motor_set_mit(motor_t *m, float pos, float vel, float kp, float kd, float torque)
{
    float limited;

    if (!cfg_valid(m))
    {
        return false;
    }

    if (m->mode != MOTOR_MODE_MIT)
    {
        return false;
    }

    if ((!isfinite(pos)) || (!isfinite(vel)) ||
        (!isfinite(kp)) || (!isfinite(kd)) || (!isfinite(torque)))
    {
        return false;
    }

    if ((kp < 0.0f) || (kd < 0.0f))
    {
        return false;
    }

    limited = clampf(pos, m->limit_min, m->limit_max);

    m->mit_vel_rad_s = vel;
    m->mit_kp        = kp;
    m->mit_kd        = kd;
    m->mit_torque_nm = torque;

    return m->ops->set_output(m, limited);
}

bool motor_enable(motor_t *m, bool on)
{
    if (!cfg_valid(m))
    {
        return false;
    }
    if (m->ops->enable == NULL)
    {
        return false;
    }
    return m->ops->enable(m, on);
}

void motor_update(motor_t *m, uint32_t now_ms)
{
    if (m == NULL)
    {
        return;
    }

    /* 从未收到反馈时不判掉线：上电初期正常 */
    if (!m->state.primed)
    {
        m->state.online = false;
        return;
    }

    /* 无符号相减，天然处理 32 位回绕 */
    m->state.online = ((now_ms - m->state.last_rx_ms) <= m->timeout_ms);
}
