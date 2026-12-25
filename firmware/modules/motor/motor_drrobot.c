/**
  ******************************************************************************
  * @file    motor_drrobot.c
  * @brief   大然 DrEmpower PD-01-45D 驱动（CAN）
  ******************************************************************************
  */
#include "motor_drrobot.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#define DR_CMD_SYSTEM               0x08U
#define DR_CMD_SET_ANGLE_MODE0      0x19U
#define DR_CMD_READ_PROPERTY        0x1EU
#define DR_CMD_WRITE_PROPERTY       0x1FU

#define DR_ORDER_CLEAR_ERROR        0x04U
#define DR_ORDER_ESTOP              0x06U
#define DR_ORDER_SAVE_CONFIG        0x01U
#define DR_ADDR_AXIS_STATE          30003U
#define DR_AXIS_STATE_CLOSED_LOOP   8U
#define DR_TYPE_FLOAT               0U
#define DR_TYPE_U32                 3U

#define DR_POLL_INTERVAL_MS         2U
#define DR_POLL_TIMEOUT_MS          50U
#define DR_POLL_COUNT               5U

#define DR_TWO_PI                   6.28318530718f
#define DR_DEG_TO_RAD               0.01745329252f
#define DR_RAD_TO_DEG               57.2957795131f

typedef struct
{
    motor_t *m;
    bool     pending;
    bool     has_cmd;        /**< 是否已下发过目标位置；没下发过就不能发 0° */
    uint16_t pending_addr;
    uint16_t next_index;
    uint32_t last_req_ms;
    float    temp_motor;
    float    temp_board;
    bool     debug_read_wait;
    bool     debug_read_done;
    uint16_t debug_read_addr;
    float    debug_read_value;
} dr_entry_t;

static dr_entry_t  s_entries[MOTOR_DRROBOT_MAX];
static uint16_t    s_count = 0U;
static can_tx_fn_t s_tx    = NULL;

static const uint16_t k_poll_addrs[DR_POLL_COUNT] =
{
    DR_ADDR_ANGLE,
    DR_ADDR_SPEED,
    DR_ADDR_TORQUE,
    DR_ADDR_MOTOR_TEMP,
    DR_ADDR_BOARD_TEMP
};

/* ==========================================================================
 *  工具
 * ========================================================================== */

static dr_entry_t *dr_find_entry(motor_t *m)
{
    uint16_t i;

    for (i = 0U; i < s_count; i++)
    {
        if (s_entries[i].m == m)
        {
            return &s_entries[i];
        }
    }

    return NULL;
}

static float dr_parse_f32(const uint8_t *p)
{
    uint32_t u;
    float    f;

    u = (uint32_t)p[0]
      | ((uint32_t)p[1] << 8)
      | ((uint32_t)p[2] << 16)
      | ((uint32_t)p[3] << 24);

    (void)memcpy(&f, &u, sizeof(f));
    return f;
}

static void dr_pack_f32(uint8_t *p, float f)
{
    uint32_t u;

    (void)memcpy(&u, &f, sizeof(u));

    p[0] = (uint8_t)(u & 0xFFU);
    p[1] = (uint8_t)((u >> 8) & 0xFFU);
    p[2] = (uint8_t)((u >> 16) & 0xFFU);
    p[3] = (uint8_t)((u >> 24) & 0xFFU);
}

static bool dr_send_set_angle(motor_t *m, float angle_deg)
{
    uint8_t  data[8];
    uint16_t filter_raw;
    float    f;

    if ((m == NULL) || (s_tx == NULL) || (!isfinite(angle_deg)))
    {
        return false;
    }

    (void)memset(data, 0, sizeof(data));

    /* 字节 0..3：目标角度（float32，单位度，小端） */
    dr_pack_f32(&data[0], angle_deg);

    /* 字节 4..5：目标转速（r/min * 100），mode=0 时不起作用 */
    data[4] = 0U;
    data[5] = 0U;

    /* 字节 6..7：角度输入滤波带宽（Hz * 100） */
    f = MOTOR_DRROBOT_FILTER_BW_HZ / 0.01f;
    if (f < 0.0f)
    {
        f = 0.0f;
    }
    if (f > 65535.0f)
    {
        f = 65535.0f;
    }
    filter_raw = (uint16_t)f;

    data[6] = (uint8_t)(filter_raw & 0xFFU);
    data[7] = (uint8_t)((filter_raw >> 8) & 0xFFU);

    return s_tx(m->can_bus,
                (uint16_t)(m->ctrl_id | DR_CMD_SET_ANGLE_MODE0),
                data, 8U);
}

static bool dr_send_system_order(motor_t *m, uint8_t order_num)
{
    uint8_t data[8];

    if ((m == NULL) || (s_tx == NULL))
    {
        return false;
    }

    (void)memset(data, 0, sizeof(data));

    /* 系统控制指令：低 32 位为 order_num，其余为 0。
     * 官方库 type_data={3,1,1} → u32 order_num + u16 0 + u16 0（小端）。 */
    data[0] = order_num;
    data[1] = 0U;
    data[2] = 0U;
    data[3] = 0U;
    data[4] = 0U;
    data[5] = 0U;
    data[6] = 0U;
    data[7] = 0U;

    return s_tx(m->can_bus,
                (uint16_t)(m->ctrl_id | DR_CMD_SYSTEM),
                data, 8U);
}

static bool dr_send_estop(motor_t *m)
{
    return dr_send_system_order(m, DR_ORDER_ESTOP);
}

/**
 * @brief 写属性（CMD_ID=0x1F）：u16 地址 | u16 类型 | 32 位值（小端）
 */
static bool dr_send_write_u32(motor_t *m, uint16_t addr, uint32_t value)
{
    uint8_t data[8];

    if ((m == NULL) || (s_tx == NULL))
    {
        return false;
    }

    (void)memset(data, 0, sizeof(data));
    data[0] = (uint8_t)(addr & 0xFFU);
    data[1] = (uint8_t)((addr >> 8) & 0xFFU);
    data[2] = (uint8_t)(DR_TYPE_U32 & 0xFFU);
    data[3] = 0U;
    data[4] = (uint8_t)(value & 0xFFU);
    data[5] = (uint8_t)((value >> 8) & 0xFFU);
    data[6] = (uint8_t)((value >> 16) & 0xFFU);
    data[7] = (uint8_t)((value >> 24) & 0xFFU);

    return s_tx(m->can_bus,
                (uint16_t)(m->ctrl_id | DR_CMD_WRITE_PROPERTY),
                data, 8U);
}

static bool dr_send_set_closed_loop(motor_t *m)
{
    return dr_send_write_u32(m, DR_ADDR_AXIS_STATE, DR_AXIS_STATE_CLOSED_LOOP);
}

static bool dr_send_read(motor_t *m, uint16_t addr)
{
    uint8_t data[8];

    if ((m == NULL) || (s_tx == NULL))
    {
        return false;
    }

    (void)memset(data, 0, sizeof(data));

    /* 参数读取：data[0..1] 参数键码，data[2..3] 数据类型代号（0=float） */
    data[0] = (uint8_t)(addr & 0xFFU);
    data[1] = (uint8_t)((addr >> 8) & 0xFFU);
    data[2] = (uint8_t)(DR_TYPE_FLOAT & 0xFFU);
    data[3] = 0U;

    return s_tx(m->can_bus,
                (uint16_t)(m->ctrl_id | DR_CMD_READ_PROPERTY),
                data, 8U);
}

static bool dr_send_write_f32(motor_t *m, uint16_t addr, float value)
{
    uint8_t data[8];

    if ((m == NULL) || (s_tx == NULL) || (!isfinite(value)))
    {
        return false;
    }
    (void)memset(data, 0, sizeof(data));
    data[0] = (uint8_t)(addr & 0xFFU);
    data[1] = (uint8_t)((addr >> 8) & 0xFFU);
    data[2] = (uint8_t)(DR_TYPE_FLOAT & 0xFFU);
    data[3] = 0U;
    dr_pack_f32(&data[4], value);
    return s_tx(m->can_bus,
                (uint16_t)(m->ctrl_id | DR_CMD_WRITE_PROPERTY),
                data, 8U);
}

/* ==========================================================================
 *  驱动操作
 * ========================================================================== */

static bool dr_set_output(motor_t *m, float target)
{
    dr_entry_t *e = dr_find_entry(m);

    m->cmd = target;   /* 单位：弧度（输出轴） */
    if (e != NULL)
    {
        e->has_cmd = true;
    }
    return true;
}

static void dr_on_feedback(motor_t *m, const uint8_t *data, uint8_t len, uint32_t now_ms)
{
    dr_entry_t *e;
    uint16_t    echo_addr;
    uint16_t    echo_type;
    float       value;

    (void)now_ms;

    if (m == NULL)
    {
        return;
    }

    e = dr_find_entry(m);
    if ((e == NULL) || (!e->pending))
    {
        m->state.rx_err++;
        return;
    }

    if (len != 8U)
    {
        m->state.rx_err++;
        return;
    }

    /* 示例里响应帧前 4 字节为 0；若厂商回显参数键码/类型则一并校验 */
    echo_addr = (uint16_t)((uint16_t)data[0] | ((uint16_t)data[1] << 8));
    echo_type = (uint16_t)((uint16_t)data[2] | ((uint16_t)data[3] << 8));

    if ((echo_addr != 0U) && (echo_addr != e->pending_addr))
    {
        m->state.rx_err++;
        return;
    }
    if ((echo_type != 0U) && (echo_type != DR_TYPE_FLOAT))
    {
        m->state.rx_err++;
        return;
    }

    value = dr_parse_f32(&data[4]);

    if (e->debug_read_wait && (e->pending_addr == e->debug_read_addr))
    {
        e->debug_read_value = value;
        e->debug_read_done = true;
        e->debug_read_wait = false;
    }

    switch (e->pending_addr)
    {
    case DR_ADDR_ANGLE:
        m->state.pos_rad    = m->dir * (value * DR_DEG_TO_RAD);
        m->state.raw_pos    = (int32_t)value;   /* 仅调试用：整数度 */
        m->state.angle_init = true;
        break;

    case DR_ADDR_SPEED:
        m->state.vel_rad_s = m->dir * (value * DR_TWO_PI / 60.0f);
        break;

    case DR_ADDR_TORQUE:
        m->state.torque_nm = m->dir * value;
        break;

    case DR_ADDR_MOTOR_TEMP:
        e->temp_motor = value;
        m->state.temp_c = (e->temp_motor > e->temp_board)
                        ? e->temp_motor : e->temp_board;
        break;

    case DR_ADDR_BOARD_TEMP:
        e->temp_board = value;
        m->state.temp_c = (e->temp_motor > e->temp_board)
                        ? e->temp_motor : e->temp_board;
        break;

    default:
        break;
    }

    e->pending = false;
}

static const motor_ops_t DR_OPS =
{
    .init        = NULL,
    .set_output  = dr_set_output,
    .enable      = NULL,
    .on_feedback = dr_on_feedback,
};

/* ==========================================================================
 *  对外接口
 * ========================================================================== */

void motor_drrobot_set_tx(can_tx_fn_t fn)
{
    s_tx = fn;
}

void motor_drrobot_reset(void)
{
    uint16_t i;

    for (i = 0U; i < MOTOR_DRROBOT_MAX; i++)
    {
        s_entries[i].m            = NULL;
        s_entries[i].pending      = false;
        s_entries[i].has_cmd      = false;
        s_entries[i].pending_addr = 0U;
        s_entries[i].next_index   = 0U;
        s_entries[i].last_req_ms  = 0U;
        s_entries[i].temp_motor   = 0.0f;
        s_entries[i].temp_board   = 0.0f;
        s_entries[i].debug_read_wait = false;
        s_entries[i].debug_read_done = false;
        s_entries[i].debug_read_addr = 0U;
        s_entries[i].debug_read_value = 0.0f;
    }
    s_count = 0U;
}

uint16_t motor_drrobot_count(void)
{
    return s_count;
}

bool motor_drrobot_attach(motor_t *m)
{
    uint16_t i;
    uint16_t can_id;

    if (m == NULL)
    {
        return false;
    }

    if (m->kind != MOTOR_KIND_DR_PD01)
    {
        return false;
    }

    /* ctrl_id 必须是 (CAN_ID << 5) 的基址 */
    if ((m->ctrl_id & 0x1FU) != 0U)
    {
        return false;
    }

    can_id = (uint16_t)(m->ctrl_id >> 5);
    if ((can_id < 1U) || (can_id > 63U))
    {
        return false;
    }

    if ((m->mode != MOTOR_MODE_OFF) && (m->mode != MOTOR_MODE_POSITION))
    {
        return false;
    }

    if (s_count >= MOTOR_DRROBOT_MAX)
    {
        return false;
    }

    for (i = 0U; i < s_count; i++)
    {
        if ((s_entries[i].m != NULL) &&
            (s_entries[i].m->can_bus == m->can_bus) &&
            (s_entries[i].m->ctrl_id == m->ctrl_id))
        {
            return false;
        }
    }

    m->mode = MOTOR_MODE_POSITION;
    m->ops  = &DR_OPS;

    /* 参数读取响应的帧 ID 就是 (基址 | 0x1E)，注册给 motor_mgr 用 */
    m->fb_id = (uint16_t)(m->ctrl_id | DR_CMD_READ_PROPERTY);

    s_entries[s_count].m            = m;
    s_entries[s_count].pending      = false;
    s_entries[s_count].has_cmd      = false;
    s_entries[s_count].pending_addr = 0U;
    s_entries[s_count].next_index   = 0U;
    s_entries[s_count].last_req_ms  = 0U;
    s_entries[s_count].temp_motor   = 0.0f;
    s_entries[s_count].temp_board   = 0.0f;
    s_entries[s_count].debug_read_wait = false;
    s_entries[s_count].debug_read_done = false;
    s_entries[s_count].debug_read_addr = 0U;
    s_entries[s_count].debug_read_value = 0.0f;

    s_count++;

    return true;
}

uint8_t motor_drrobot_flush(void)
{
    uint16_t i;
    uint8_t  sent = 0U;

    if (s_tx == NULL)
    {
        return 0U;
    }

    for (i = 0U; i < s_count; i++)
    {
        motor_t *m = s_entries[i].m;
        bool     ok;

        if (m == NULL)
        {
            continue;
        }

        if ((m->mode == MOTOR_MODE_POSITION) && s_entries[i].has_cmd)
        {
            float angle_deg = m->dir * m->cmd * DR_RAD_TO_DEG;

            ok = dr_send_set_angle(m, angle_deg);
        }
        else
        {
            /* 非位置模式或还没下发过目标：发急停。
             * 绝不能拿 cmd 的默认值 0° 去命令电机。 */
            ok = dr_send_estop(m);
        }

        if (ok)
        {
            sent++;
        }
    }

    return sent;
}

void motor_drrobot_poll(uint32_t now_ms)
{
    uint16_t i;

    if (s_tx == NULL)
    {
        return;
    }

    for (i = 0U; i < s_count; i++)
    {
        dr_entry_t *e = &s_entries[i];
        motor_t    *m = e->m;
        uint16_t    addr;

        if (m == NULL)
        {
            continue;
        }

        if (e->pending)
        {
            if ((now_ms - e->last_req_ms) > DR_POLL_TIMEOUT_MS)
            {
                e->pending = false;
            }
            else
            {
                continue;
            }
        }

        if ((now_ms - e->last_req_ms) < DR_POLL_INTERVAL_MS)
        {
            continue;
        }

        addr = k_poll_addrs[e->next_index];

        if (dr_send_read(m, addr))
        {
            e->pending     = true;
            e->pending_addr = addr;
            e->next_index  = (uint16_t)((e->next_index + 1U) % DR_POLL_COUNT);
        }

        e->last_req_ms = now_ms;
    }
}

/**
 * @brief 调试：请求读一个大然属性（走现有 pending 机制，响应由 motor_drrobot_take_property 取）
 * @note 读的是 float 类型（32102..32108 等都是 float）。若总线正忙返回 false，稍后重发即可。
 */
bool motor_drrobot_request_property(motor_t *m, uint16_t addr, uint32_t now_ms)
{
    dr_entry_t *e = dr_find_entry(m);

    if ((m == NULL) || (e == NULL) || (s_tx == NULL) || e->pending)
    {
        return false;
    }
    if (!dr_send_read(m, addr))
    {
        return false;
    }
    e->pending = true;
    e->pending_addr = addr;
    e->last_req_ms = now_ms;
    e->debug_read_addr = addr;
    e->debug_read_value = 0.0f;
    e->debug_read_done = false;
    e->debug_read_wait = true;
    return true;
}

bool motor_drrobot_take_property(motor_t *m, uint16_t *addr, float *value)
{
    dr_entry_t *e = dr_find_entry(m);

    if ((e == NULL) || (!e->debug_read_done))
    {
        return false;
    }
    if (addr != NULL) *addr = e->debug_read_addr;
    if (value != NULL) *value = e->debug_read_value;
    e->debug_read_done = false;
    return true;
}

void motor_drrobot_cancel_property(motor_t *m)
{
    dr_entry_t *e = dr_find_entry(m);

    if (e != NULL)
    {
        e->debug_read_wait = false;
    }
}

/**
 * @brief 调试：写一个大然 float 属性（CMD 0x1F，type=float）
 * @return false=没发出去或上一次轮询还挂着；写入是否成功请随后用 request_property 读回确认
 */
bool motor_drrobot_write_property_f32(motor_t *m, uint16_t addr, float value, uint32_t now_ms)
{
    dr_entry_t *e = dr_find_entry(m);

    if ((m == NULL) || (e == NULL) || (s_tx == NULL) || e->pending || (!isfinite(value)))
    {
        return false;
    }
    if (!dr_send_write_f32(m, addr, value))
    {
        return false;
    }
    /* 写命令不一定有应答；占住 pending 一小段（50ms 超时会自动释放）避免轮询撞上 */
    e->pending = true;
    e->pending_addr = 0xFFFFU;
    e->last_req_ms = now_ms;
    return true;
}

/** @brief 大然系统命令：保存当前配置到电机（order_num=0x01） */
bool motor_drrobot_save_config(motor_t *m)
{
    return dr_send_system_order(m, DR_ORDER_SAVE_CONFIG);
}

bool motor_drrobot_estop(motor_t *m)
{
    if ((m == NULL) || (m->ops != &DR_OPS))
    {
        return false;
    }

    return dr_send_estop(m);
}

/**
 * @brief 清除错误标志（系统指令 order_num=0x04）。
 * @note  官方库说明：急停/故障后电机进入 IDLE 待机并置 ERROR_ESTOP_REQUESTED，
 *        不再响应 set_angle；必须先 clear_error，再 set_mode=2（闭环）。
 */
bool motor_drrobot_clear_error(motor_t *m)
{
    if ((m == NULL) || (m->ops != &DR_OPS))
    {
        return false;
    }

    return dr_send_system_order(m, DR_ORDER_CLEAR_ERROR);
}

/**
 * @brief 写属性 AXIS_STATE(30003)=8（闭环控制模式）
 */
bool motor_drrobot_set_closed_loop(motor_t *m)
{
    if ((m == NULL) || (m->ops != &DR_OPS))
    {
        return false;
    }

    return dr_send_set_closed_loop(m);
}

/**
 * @brief 急停/错误后的恢复序列：clear_error -> AXIS_STATE=8（闭环）
 * @note  只清错误并回闭环，不下发任何位置/速度/力矩目标；调用后需重新发目标。
 */
bool motor_drrobot_recover(motor_t *m)
{
    if ((m == NULL) || (m->ops != &DR_OPS))
    {
        return false;
    }

    {
        bool cleared = dr_send_system_order(m, DR_ORDER_CLEAR_ERROR);
        bool mode_ok = dr_send_set_closed_loop(m);
        return (cleared && mode_ok);
    }
}
