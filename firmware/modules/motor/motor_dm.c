/**
  ******************************************************************************
  * @file    motor_dm.c
  * @brief   达妙 DM4310 驱动（MIT 模式）
  ******************************************************************************
  */
#include "motor_dm.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

/* MIT 帧的命令位布局：
 *   [0..1] 位置 16 位
 *   [2..3] 速度 12 位 + kp 高 4 位
 *   [4]    kp 低 8 位
 *   [5]    kd 高 8 位
 *   [6]    kd 低 4 位 + 力矩高 4 位
 *   [7]    力矩低 8 位
 * 全部按高字节在前的顺序写入。 */

static motor_t     *s_motors[MOTOR_DM_MAX];
static uint16_t     s_count = 0U;
static can_tx_fn_t  s_tx    = NULL;

/* ==========================================================================
 *  换算工具
 * ========================================================================== */

/**
 * @brief 无符号整数 -> 浮点（MIT 均匀映射）
 */
static float dm_u_to_f(uint16_t raw, float min, float max, uint8_t bits)
{
    float scale = (float)((1UL << bits) - 1UL);

    return min + ((float)raw / scale) * (max - min);
}

/**
 * @brief 浮点 -> 无符号整数（先限幅，再映射；截断，与官方参考实现一致）
 */
static uint16_t dm_f_to_u(float x, float min, float max, uint8_t bits)
{
    float span;
    float scale;

    if (!isfinite(x))
    {
        return 0U;
    }

    if (x < min)
    {
        x = min;
    }
    if (x > max)
    {
        x = max;
    }

    span  = max - min;
    scale = (float)((1UL << bits) - 1UL);

    if (span <= 0.0f)
    {
        return 0U;
    }

    return (uint16_t)(((x - min) / span) * scale);
}

static void dm_pack_mit(uint8_t out[8], float pos, float vel,
                        float kp, float kd, float torque)
{
    uint16_t p_raw;
    uint16_t v_raw;
    uint16_t kp_raw;
    uint16_t kd_raw;
    uint16_t t_raw;

    p_raw  = dm_f_to_u(pos, -DM4310_P_MAX_RAD, DM4310_P_MAX_RAD, 16U);
    v_raw  = dm_f_to_u(vel, -DM4310_V_MAX_RAD_S, DM4310_V_MAX_RAD_S, 12U);
    kp_raw = dm_f_to_u(kp, 0.0f, DM4310_KP_MAX, 12U);
    kd_raw = dm_f_to_u(kd, 0.0f, DM4310_KD_MAX, 12U);
    t_raw  = dm_f_to_u(torque, -DM4310_T_MAX_NM, DM4310_T_MAX_NM, 12U);

    out[0] = (uint8_t)((p_raw >> 8) & 0xFFU);
    out[1] = (uint8_t)(p_raw & 0xFFU);

    out[2] = (uint8_t)((v_raw >> 4) & 0xFFU);
    out[3] = (uint8_t)((((v_raw & 0x0FU) << 4) | ((kp_raw >> 8) & 0x0FU)));

    out[4] = (uint8_t)(kp_raw & 0xFFU);

    out[5] = (uint8_t)((kd_raw >> 4) & 0xFFU);
    out[6] = (uint8_t)((((kd_raw & 0x0FU) << 4) | ((t_raw >> 8) & 0x0FU)));

    out[7] = (uint8_t)(t_raw & 0xFFU);
}

/* ==========================================================================
 *  驱动操作
 * ========================================================================== */

static void dm_on_feedback(motor_t *m, const uint8_t *data, uint8_t len, uint32_t now_ms)
{
    uint16_t p_raw;
    uint16_t v_raw;
    uint16_t t_raw;
    float    pos;
    float    vel;
    float    torque;
    uint8_t  status;
    uint8_t  ctrl_id;
    uint8_t  temp_mos;
    uint8_t  temp_rotor;
    uint8_t  err;

    (void)now_ms;

    if (len != 8U)
    {
        m->state.rx_err++;
        return;
    }

    /* DM-J4310-2EC V1.1 反馈帧（手册 Usage/Feedback Frame）：
     *   data[0] = (ERR << 4) | (CAN_ID & 0x0F)
     *   data[1..2] 位置 16 位；[3] 速度高 8 位；[4] 速度低 4 位 + 力矩高 4 位；
     *   [5] 力矩低 8 位；[6] MOS 温度；[7] 线圈温度。
     * 不是旧格式的 pos[0..1] / vel[2..3] / torque[3..4]：那会把 data[0] 的
     * ERR/ID 当成位置高字节，读出的速度/力矩/温度全是错的（S1 实测抓到）。 */
    status   = data[0];
    ctrl_id  = (uint8_t)(status & 0x0FU);
    err      = (uint8_t)(status >> 4);
    p_raw    = (uint16_t)(((uint16_t)data[1] << 8) | (uint16_t)data[2]);
    v_raw    = (uint16_t)(((uint16_t)data[3] << 4) | ((uint16_t)data[4] >> 4));
    t_raw    = (uint16_t)((((uint16_t)data[4] & 0x0FU) << 8) | (uint16_t)data[5]);
    temp_mos   = data[6];
    temp_rotor = data[7];

    /* 帧来自错误的电机说明参数或总线串扰，丢弃，别污染状态 */
    if (ctrl_id != (uint8_t)(m->ctrl_id & 0x0FU))
    {
        m->state.rx_err++;
        return;
    }

    pos    = dm_u_to_f(p_raw, -DM4310_P_MAX_RAD, DM4310_P_MAX_RAD, 16U);
    vel    = dm_u_to_f(v_raw, -DM4310_V_MAX_RAD_S, DM4310_V_MAX_RAD_S, 12U);
    torque = dm_u_to_f(t_raw, -DM4310_T_MAX_NM, DM4310_T_MAX_NM, 12U);

    m->state.raw_pos   = (int32_t)p_raw;
    m->state.pos_rad   = m->dir * pos;
    m->state.vel_rad_s = m->dir * vel;
    m->state.torque_nm = m->dir * torque;

    /* 达妙不反馈电流；电流先置 0，需要时可由力矩/扭矩常数估算 */
    m->state.current_a = 0.0f;

    /* 取 MOS 与转子温度里较高的一个，用于过热保护判断 */
    m->state.temp_c = (float)((temp_mos > temp_rotor) ? temp_mos : temp_rotor);
    /* ERR 状态码：0=失能、1=使能正常、8=过压、9=欠压、A=过流、
     * B=MOS 过温、C=线圈过温、D=通讯丢失、E=过载。 */
    m->state.error_code = err;

    /* 达妙反馈已经是输出轴绝对角度，不需要多圈累积 */
    m->state.angle_init = true;
}

static bool dm_set_output(motor_t *m, float target)
{
    /* 只记录目标；与速度/kp/kd/力矩一起在 flush 里打包 */
    m->cmd = target;
    return true;
}

static bool dm_enable_impl(motor_t *m, bool on)
{
    uint8_t data[8];

    if ((m == NULL) || (s_tx == NULL))
    {
        return false;
    }

    (void)memset(data, 0xFF, sizeof(data));
    data[7] = on ? 0xFCU : 0xFDU;

    return s_tx(m->can_bus, m->ctrl_id, data, 8U);
}

static const motor_ops_t DM_OPS =
{
    .init        = NULL,
    .set_output  = dm_set_output,
    .enable      = dm_enable_impl,
    .on_feedback = dm_on_feedback,
};

/* ==========================================================================
 *  对外接口
 * ========================================================================== */

void motor_dm_set_tx(can_tx_fn_t fn)
{
    s_tx = fn;
}

void motor_dm_reset(void)
{
    uint16_t i;

    for (i = 0U; i < MOTOR_DM_MAX; i++)
    {
        s_motors[i] = NULL;
    }
    s_count = 0U;
}

uint16_t motor_dm_count(void)
{
    return s_count;
}

bool motor_dm_attach(motor_t *m)
{
    uint16_t i;

    if (m == NULL)
    {
        return false;
    }

    if (m->kind != MOTOR_KIND_DM4310)
    {
        return false;
    }

    /* MIT 模式的命令帧 ID 使用电机 CAN_ID（0x001~0x00F） */
    if ((m->ctrl_id < 0x001U) || (m->ctrl_id > 0x00FU))
    {
        return false;
    }
    if ((m->fb_id == 0U) || (m->fb_id == m->ctrl_id))
    {
        return false;
    }

    /* 本驱动只支持 MIT；若当前是 OFF 则自动切换，其他模式视为配置错误 */
    if ((m->mode != MOTOR_MODE_OFF) && (m->mode != MOTOR_MODE_MIT))
    {
        return false;
    }

    if (s_count >= MOTOR_DM_MAX)
    {
        return false;
    }

    for (i = 0U; i < s_count; i++)
    {
        if ((s_motors[i] != NULL) &&
            (s_motors[i]->can_bus == m->can_bus) &&
            ((s_motors[i]->ctrl_id == m->ctrl_id) ||
             (s_motors[i]->fb_id == m->fb_id)))
        {
            return false;
        }
    }

    m->mode = MOTOR_MODE_MIT;
    m->ops  = &DM_OPS;

    s_motors[s_count] = m;
    s_count++;

    return true;
}

uint8_t motor_dm_flush(void)
{
    uint16_t i;
    uint8_t  sent = 0U;

    if (s_tx == NULL)
    {
        return 0U;
    }

    for (i = 0U; i < s_count; i++)
    {
        motor_t *m = s_motors[i];
        uint8_t  data[8];
        float    cmd_pos;
        float    cmd_vel;
        float    cmd_kp;
        float    cmd_kd;
        float    cmd_torque;

        if (m == NULL)
        {
            continue;
        }

        if (m->mode == MOTOR_MODE_MIT)
        {
            /* 把目标从本工程坐标翻到电机坐标 */
            cmd_pos    = m->dir * m->cmd;
            cmd_vel    = m->dir * m->mit_vel_rad_s;
            cmd_kp     = m->mit_kp;
            cmd_kd     = m->mit_kd;
            cmd_torque = m->dir * m->mit_torque_nm;
        }
        else
        {
            /* 非 MIT 模式一律发零力矩，避免保留上一次的力矩 */
            cmd_pos    = 0.0f;
            cmd_vel    = 0.0f;
            cmd_kp     = 0.0f;
            cmd_kd     = 0.0f;
            cmd_torque = 0.0f;
        }

        dm_pack_mit(data, cmd_pos, cmd_vel, cmd_kp, cmd_kd, cmd_torque);

        if (s_tx(m->can_bus, m->ctrl_id, data, 8U))
        {
            sent++;
        }
    }

    return sent;
}

bool motor_dm_enable(motor_t *m, bool on)
{
    if ((m == NULL) || (m->ops == NULL))
    {
        return false;
    }

    if (m->kind != MOTOR_KIND_DM4310)
    {
        return false;
    }

    return dm_enable_impl(m, on);
}
