/**
  ******************************************************************************
  * @file    motor_dji.c
  * @brief   大疆 M3508(C620) / M2006(C610) / GM6020 驱动实现
  ******************************************************************************
  */
#include "motor_dji.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

/* ==========================================================================
 *  量程常数
 *  ★ = 已按官方手册核对
 *  未标 = 按业界通行值，上板前用实操确认
 * ========================================================================== */

/** 编码器一圈的分辨率（两种电机都是 13 位） ★ */
#define DJI_ENC_RANGE       8192
#define DJI_ENC_HALF        4096
#define DJI_2PI             6.28318530718f

/** M3508 减速比 3591/187 ≈ 19.2032 ★（P36 行星减速） */
#define DJI_M3508_GEAR      19.2032085561f

/** M3508 电流量程：±16384 <-> ±20A ★ */
#define DJI_M3508_CUR_RAW   16384.0f
#define DJI_M3508_CUR_A     20.0f

/** M2006 减速比 36:1 ★（P36） */
#define DJI_M2006_GEAR      36.0f

/** M2006+C610 电流量程：±10000 <-> ±10A ★（C610 手册） */
#define DJI_M2006_CUR_RAW   10000.0f
#define DJI_M2006_CUR_A     10.0f

/** GM6020 电压控制量程：±25000 <-> ±25V（1 LSB = 1 mV）★
 *  依据 RoboMaster GM6020 使用说明（2023-10-13）：「电压给定值范围 -25000~0~25000」 */
#define DJI_GM6020_VOL_RAW  25000.0f
#define DJI_GM6020_VOL_V    25.0f

/** GM6020 电流控制/反馈实际转矩电流：±16384 <-> ±3A ★
 *  电流控制帧 0x1FE 仅在 Assistant 打开电流环开关后有效（橙灯常亮时就是该模式）。 */
#define DJI_GM6020_CUR_RAW  16384.0f
#define DJI_GM6020_CUR_A    3.0f

/** M3508 反馈电流量程与指令一致 ★ */
#define DJI_M3508_CUR_FB_RAW 16384.0f

/* ==========================================================================
 *  内部表
 * ========================================================================== */

static motor_t     *s_motors[MOTOR_DJI_MAX];
static uint16_t     s_count = 0U;
static can_tx_fn_t  s_tx    = NULL;

/* ==========================================================================
 *  工具
 * ========================================================================== */

static int32_t round_i32(float v)
{
    return (int32_t)((v >= 0.0f) ? (v + 0.5f) : (v - 0.5f));
}

static int32_t clamp_i32(int32_t v, int32_t lo, int32_t hi)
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

/* DJI 电机/电调 CAN 帧是大端序：高字节在前（官方手册 DATA[0]=高 8 位）。 */
static uint16_t rd_u16_be(const uint8_t *p)
{
    return (uint16_t)(((uint16_t)p[0] << 8) | (uint16_t)p[1]);
}

/**
 * @brief 由反馈 ID 推出电机在控制帧里的序号（1 起）
 * @return 0 表示 ID 越界
 */
static uint8_t dji_index_of(const motor_t *m)
{
    int32_t id;

    if ((m->kind == MOTOR_KIND_M3508) || (m->kind == MOTOR_KIND_M2006))
    {
        /* 反馈 0x201~0x208 -> 1~8 */
        id = (int32_t)m->fb_id - 0x200;
        if ((id < 1) || (id > 8))
        {
            return 0U;
        }
    }
    else if (m->kind == MOTOR_KIND_GM6020)
    {
        /* 反馈 0x205~0x20B -> 1~7 */
        id = (int32_t)m->fb_id - 0x204;
        if ((id < 1) || (id > 7))
        {
            return 0U;
        }
    }
    else
    {
        return 0U;
    }

    return (uint8_t)id;
}

/**
 * @brief 控制帧里该电机占的槽位（0~3）
 */
static uint8_t dji_slot_of(const motor_t *m)
{
    uint8_t id = dji_index_of(m);

    if (id == 0U)
    {
        return 0xFFU;
    }

    return (id <= 4U) ? (uint8_t)(id - 1U) : (uint8_t)(id - 5U);
}

/**
 * @brief 该 ID 应当对应的控制帧 ID
 */
static uint16_t dji_expected_ctrl_id(const motor_t *m)
{
    uint8_t id = dji_index_of(m);

    if (id == 0U)
    {
        return 0xFFFFU;
    }

    if ((m->kind == MOTOR_KIND_M3508) || (m->kind == MOTOR_KIND_M2006))
    {
        /* 1~4 -> 0x200 电流；5~8 -> 0x1FF 电流 */
        return (id <= 4U) ? 0x200U : 0x1FFU;
    }

    /* GM6020：电压 0x1FF/0x2FF；电流环打开后的电流模式 0x1FE/0x2FE */
    if (m->kind == MOTOR_KIND_GM6020)
    {
        if (m->mode == MOTOR_MODE_CURRENT)
        {
            return (id <= 4U) ? 0x1FEU : 0x2FEU;
        }
        if (m->mode == MOTOR_MODE_VOLTAGE)
        {
            return (id <= 4U) ? 0x1FFU : 0x2FFU;
        }
        return 0xFFFFU;
    }

    return 0xFFFFU;
}

/* ==========================================================================
 *  编码：目标 -> 原始指令
 * ========================================================================== */

static int32_t dji_encode(const motor_t *m)
{
    float v;

    /* 未配置模式时一律发 0：
     * 否则电机一直沿用上一次的目标，模式切到 OFF 反而停不下来。 */
    if (m->mode == MOTOR_MODE_OFF)
    {
        return 0;
    }

    /* 指令是「本工程正方向」的量：dir=-1 时必须翻成电机原生方向。
     * 只翻角度反馈、不翻电流/电压指令，会让负 dir 的电机一给正指令就反着转。 */
    v = m->cmd * m->dir;

    if (!isfinite(v))
    {
        return 0;
    }

    if ((m->kind == MOTOR_KIND_M3508) || (m->kind == MOTOR_KIND_M2006))
    {
        float cur_max;
        float cur_raw;

        if (m->mode != MOTOR_MODE_CURRENT)
        {
            return 0;
        }

        if (m->kind == MOTOR_KIND_M2006)
        {
            cur_max = DJI_M2006_CUR_A;
            cur_raw = DJI_M2006_CUR_RAW;
        }
        else
        {
            cur_max = DJI_M3508_CUR_A;
            cur_raw = DJI_M3508_CUR_RAW;
        }

        if (v > cur_max)
        {
            v = cur_max;
        }
        if (v < -cur_max)
        {
            v = -cur_max;
        }
        return clamp_i32(round_i32(v / cur_max * cur_raw),
                         (int32_t)-cur_raw, (int32_t)cur_raw);
    }

    /* GM6020：0x1FF 电压（V）；0x1FE 电流（A，Assistant 电流环开关打开时） */
    if (m->mode == MOTOR_MODE_CURRENT)
    {
        if (v > DJI_GM6020_CUR_A)
        {
            v = DJI_GM6020_CUR_A;
        }
        if (v < -DJI_GM6020_CUR_A)
        {
            v = -DJI_GM6020_CUR_A;
        }
        return clamp_i32(round_i32(v / DJI_GM6020_CUR_A * DJI_GM6020_CUR_RAW),
                         -(int32_t)DJI_GM6020_CUR_RAW, (int32_t)DJI_GM6020_CUR_RAW);
    }

    if (m->mode != MOTOR_MODE_VOLTAGE)
    {
        return 0;
    }
    if (v > DJI_GM6020_VOL_V)
    {
        v = DJI_GM6020_VOL_V;
    }
    if (v < -DJI_GM6020_VOL_V)
    {
        v = -DJI_GM6020_VOL_V;
    }
    return clamp_i32(round_i32(v / DJI_GM6020_VOL_V * DJI_GM6020_VOL_RAW),
                     -(int32_t)DJI_GM6020_VOL_RAW, (int32_t)DJI_GM6020_VOL_RAW);
}

/* ==========================================================================
 *  解析
 * ========================================================================== */

static void dji_update_angle(motor_t *m, uint16_t raw)
{
    int32_t delta;
    float   rotor_rad;

    if (!m->state.angle_init)
    {
        m->state.raw_pos    = (int32_t)raw;
        m->state.pos_rad    = 0.0f;
        m->state.angle_init = true;
        return;
    }

    delta = (int32_t)raw - m->state.raw_pos;
    if (delta > DJI_ENC_HALF)
    {
        delta -= DJI_ENC_RANGE;
    }
    else if (delta < -DJI_ENC_HALF)
    {
        delta += DJI_ENC_RANGE;
    }

    rotor_rad = (float)delta * (DJI_2PI / (float)DJI_ENC_RANGE);

    /* 先按减速比折算到输出轴，再应用方向 */
    m->state.pos_rad += (m->dir * rotor_rad / m->gear_ratio);
    m->state.raw_pos  = (int32_t)raw;
}

static void dji_on_feedback(motor_t *m, const uint8_t *data, uint8_t len, uint32_t now_ms)
{
    uint16_t raw;
    int16_t  rpm;
    int16_t  cur;
    float    vel_rotor;
    float    cur_a;

    (void)now_ms;

    if (len < 8U)
    {
        m->state.rx_err++;
        return;
    }

    raw = rd_u16_be(&data[0]);
    rpm = (int16_t)rd_u16_be(&data[2]);
    cur = (int16_t)rd_u16_be(&data[4]);

    if (raw > (DJI_ENC_RANGE - 1))
    {
        /* 角度越界说明帧内容不可信，别拿它去累积 */
        m->state.rx_err++;
        return;
    }

    dji_update_angle(m, raw);

    /* 转速：转子 rpm -> 输出轴 rad/s */
    vel_rotor = (float)rpm * (DJI_2PI / 60.0f);
    m->state.vel_rad_s = m->dir * vel_rotor / m->gear_ratio;

    /* 电流：按型号换算后乘 dir，变成「本工程正方向上的有符号力矩电流」。
     * 这样 dir=-1 时，正指令对应负的原始电流，负的原始电流反馈回来仍是正的
     * state.current_a，与正指令一致。 */
    if (m->kind == MOTOR_KIND_M3508)
    {
        cur_a = (float)cur / DJI_M3508_CUR_FB_RAW * DJI_M3508_CUR_A;
    }
    else if (m->kind == MOTOR_KIND_M2006)
    {
        cur_a = (float)cur / DJI_M2006_CUR_RAW * DJI_M2006_CUR_A;
    }
    else
    {
        cur_a = (float)cur / DJI_GM6020_CUR_RAW * DJI_GM6020_CUR_A;
    }
    m->state.current_a = m->dir * cur_a;

    /* 扭矩需要 Kt 标定，DJI 反馈只给电流，本驱动不猜 */
    m->state.torque_nm = 0.0f;

    /* C610 的 data[6] 是 Null，没有温度；不能当 0℃ 解读成温度 */
    if (m->kind == MOTOR_KIND_M2006)
    {
        m->state.temp_c = 0.0f;
    }
    else
    {
        m->state.temp_c = (float)data[6];
    }
}

static bool dji_set_output(motor_t *m, float target)
{
    /* 只记录，不立即发：同一帧要装 4 个电机，统一由 motor_dji_flush() 发出 */
    m->cmd = target;
    return true;
}

static const motor_ops_t DJI_OPS =
{
    .init        = NULL,
    .set_output  = dji_set_output,
    .enable      = NULL,
    .on_feedback = dji_on_feedback,
};

/* ==========================================================================
 *  对外接口
 * ========================================================================== */

void motor_dji_set_tx(can_tx_fn_t fn)
{
    s_tx = fn;
}

void motor_dji_reset(void)
{
    uint16_t i;

    for (i = 0U; i < MOTOR_DJI_MAX; i++)
    {
        s_motors[i] = NULL;
    }
    s_count = 0U;
}

uint16_t motor_dji_count(void)
{
    return s_count;
}

bool motor_dji_attach(motor_t *m)
{
    uint16_t i;
    uint16_t expected;

    if (m == NULL)
    {
        return false;
    }

    if ((m->kind != MOTOR_KIND_M3508) &&
        (m->kind != MOTOR_KIND_M2006) &&
        (m->kind != MOTOR_KIND_GM6020))
    {
        return false;
    }

    if (s_count >= MOTOR_DJI_MAX)
    {
        return false;
    }

    expected = dji_expected_ctrl_id(m);
    if (expected == 0xFFFFU)
    {
        return false;       /* ID 越界 */
    }
    if (m->ctrl_id != expected)
    {
        /* 典型错误：GM6020 配了自己的 ID 却抄了 M3508 的控制帧。
         * 不拦下来就会把电压值当电流发出去。 */
        return false;
    }

    /* 同一 (总线, 控制帧, 槽位) 不能重复 */
    for (i = 0U; i < s_count; i++)
    {
        if ((s_motors[i] != NULL) &&
            (s_motors[i]->can_bus == m->can_bus) &&
            (s_motors[i]->ctrl_id == m->ctrl_id) &&
            (dji_slot_of(s_motors[i]) == dji_slot_of(m)))
        {
            return false;
        }
    }

    m->ops = &DJI_OPS;

    s_motors[s_count] = m;
    s_count++;

    return true;
}

static bool dji_is_attached(const motor_t *m)
{
    uint16_t i;

    for (i = 0U; i < s_count; i++)
    {
        if (s_motors[i] == m)
        {
            return true;
        }
    }
    return false;
}

/**
 * @brief 给 list[0..count) 里的电机构建并发送控制帧
 * @note  只把已纳管且出现在 list 中的电机写入对应槽位，其余槽位为 0。
 */
static uint8_t dji_flush_list(const motor_t *const *list, uint8_t count)
{
    uint8_t  handled[MOTOR_DJI_MAX];
    uint8_t  i;
    uint8_t  j;
    uint8_t  sent = 0U;

    if ((list == NULL) || (count == 0U) || (count > MOTOR_DJI_MAX) || (s_tx == NULL))
    {
        return 0U;
    }

    (void)memset(handled, 0, sizeof(handled));

    for (i = 0U; i < count; i++)
    {
        uint8_t  buf[8];
        uint8_t  bus;
        uint16_t ctrl;
        const motor_t *head;

        if ((handled[i] != 0U) || (list[i] == NULL) || (!dji_is_attached(list[i])))
        {
            continue;
        }

        head = list[i];
        bus  = head->can_bus;
        ctrl = head->ctrl_id;

        (void)memset(buf, 0, sizeof(buf));

        for (j = i; j < count; j++)
        {
            const motor_t *m = list[j];
            uint8_t  slot;
            int32_t  raw;

            if ((handled[j] != 0U) || (m == NULL) ||
                (!dji_is_attached(m)) ||
                (m->can_bus != bus) ||
                (m->ctrl_id != ctrl))
            {
                continue;
            }

            slot = dji_slot_of(m);
            if (slot > 3U)
            {
                handled[j] = 1U;
                continue;
            }

            raw = dji_encode(m);

            /* 大端序：高字节在前（手册 DATA[0]=高 8 位，DATA[1]=低 8 位） */
            buf[slot * 2U]      = (uint8_t)((raw >> 8) & 0xFF);
            buf[(slot * 2U) + 1U] = (uint8_t)(raw & 0xFF);

            handled[j] = 1U;
        }

        if (s_tx(bus, ctrl, buf, 8U))
        {
            sent++;
        }
    }

    return sent;
}

uint8_t motor_dji_flush(void)
{
    const motor_t *list[MOTOR_DJI_MAX];
    uint16_t i;

    for (i = 0U; i < s_count; i++)
    {
        list[i] = s_motors[i];
    }

    return dji_flush_list(list, (uint8_t)s_count);
}

uint8_t motor_dji_flush_selected(const motor_t *const *motors, uint8_t count)
{
    return dji_flush_list(motors, count);
}
