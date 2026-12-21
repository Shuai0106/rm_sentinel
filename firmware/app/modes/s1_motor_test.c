/**
  ******************************************************************************
  * @file    s1_motor_test.c
  * @brief   S1 单电机安全测试通道（默认不编译，RM_S1_TEST_MOTOR=1..7 才启用）
  *
  * 只服务 S1 上板验证，不是正式控制代码：
  *   - 只登记并驱动选中的 1 个电机（由 app_init 用 motor_config_init_mask 完成）
  *   - 不会自动使能/自动出力；所有动作都要人发命令
  *   - 单条动作租约 1 s（位置 2 s），到期自动归零/失能；掉线/故障/过温也会停
  *   - 命令入口有两条：UART1 RX（文本）和 SWD 可写的 RAM mailbox
  *
  * 文本命令（一行一条，\r 或 \n 结束；大小写不敏感）：
  *   h/help      帮助
  *   i/info      打印状态
  *   e/enable    使能（仅 DM4310；需在线）
  *   s/stop      立即停止：DM 零力矩+失能 / DJI 零电流或零电压 / 大然急停
  *   t <x>       力矩/电流/电压目标：DM N·m / M3508&M2006 A / GM6020 V
  *   j <x>       位置点动：DM（需先 e）或大然，x 为相对当前位置的 rad
  *   r           大然恢复：clear_error(0x04) + AXIS_STATE=8 闭环（急停/错误后需先 r）
  *
  * 安全上限（与配置里的协议限位独立，防止 S1 误打大指令）：
  *   DM 力矩 ±0.5 N·m；GM6020 ±2 V；DJI 电流 ±0.5 A；位置点动 ±0.15 rad
  *
  * mailbox（SWD 写 g_s1_mbox_*）：
  *   1) 写 g_s1_mbox_arg_milli = 参数 x1000（整数）
  *   2) 写 g_s1_mbox_op = 操作码（1=help 2=info 3=enable 4=stop 5=torque 6=jog 7=recover）
  *   3) 写 g_s1_mbox_seq = 新的非 0 序号
  *   固件处理后写 g_s1_mbox_result（0 成功 / -1 失败 / -2 拒绝）和 g_s1_mbox_ack=seq
  ******************************************************************************
  */
#include "s1_motor_test.h"

#if (APP_S1_TEST_MOTOR != 0)

#include "main.h"

#include "log.h"
#include "motor_config.h"
#include "motor_dji.h"
#include "motor_dm.h"
#include "motor_drrobot.h"

#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#if (APP_S1_TEST_MOTOR < 1) || (APP_S1_TEST_MOTOR > 7)
#error "APP_S1_TEST_MOTOR must be 1..7"
#endif

#define S1_FLUSH_PERIOD_MS          2U
#define S1_LEASE_MS                 1000U
#define S1_LEASE_POS_MS             2000U
#define S1_LOG_PERIOD_MS            200U
#define S1_MAX_TEMP_C               70.0f
#define S1_DM_TORQUE_MAX_NM         0.5f
#define S1_DJI_CURRENT_MAX_A        0.5f
#define S1_GM6020_VOLTAGE_MAX_V     2.0f
#define S1_JOG_MAX_RAD              0.15f
#define S1_DM_POS_KP                5.0f
#define S1_DM_POS_KD                0.2f
#define S1_LINE_MAX                 48U

#define S1_RC_OK                    0
#define S1_RC_ERR                   (-1)
#define S1_RC_REFUSED               (-2)

enum
{
    S1_OP_NONE = 0,
    S1_OP_HELP = 1,
    S1_OP_INFO = 2,
    S1_OP_ENABLE = 3,
    S1_OP_STOP = 4,
    S1_OP_TORQUE = 5,
    S1_OP_JOG = 6,
    S1_OP_RECOVER = 7
};

/* ==========================================================================
 *  SWD mailbox（名字固定，便于 arm-none-eabi-nm 查地址后用 OpenOCD mww 写）
 * ========================================================================== */

volatile uint32_t g_s1_mbox_seq;
volatile uint32_t g_s1_mbox_op;
volatile int32_t  g_s1_mbox_arg_milli;
volatile uint32_t g_s1_mbox_ack;
volatile int32_t  g_s1_mbox_result;

/* ==========================================================================
 *  本地状态
 * ========================================================================== */

static motor_t           *s_motor = NULL;
static const motor_cfg_t *s_cfg = NULL;
static uint8_t            s_sel = 0U;
static bool               s_enabled = false;   /* 仅 DM4310 记录使能状态 */
static bool               s_active = false;    /* 是否有一条尚未到期的动作目标 */
static bool               s_recover_needed = false; /* 大然急停后进入 IDLE，需 r 恢复 */
static uint32_t           s_lease_until_ms = 0U;
static uint32_t           s_last_flush_ms = 0U;
static uint32_t           s_last_log_ms = 0U;
static uint32_t           s_last_mbox_seq = 0U;
static uint32_t           s_tx_frames = 0U;

static char    s_line[S1_LINE_MAX];
static uint8_t s_line_len = 0U;

static uint8_t  s_raw[8];
static uint8_t  s_raw_len = 0U;
static uint32_t s_raw_count = 0U;

/* ==========================================================================
 *  小工具
 * ========================================================================== */

static const char *s1_kind_name(motor_kind_t kind)
{
    switch (kind)
    {
        case MOTOR_KIND_DM4310:  return "DM4310";
        case MOTOR_KIND_GM6020:  return "GM6020";
        case MOTOR_KIND_M3508:   return "M3508";
        case MOTOR_KIND_M2006:   return "M2006";
        case MOTOR_KIND_DR_PD01: return "PD01";
        default:                 return "?";
    }
}

static const char *s1_mode_name(motor_mode_t mode)
{
    switch (mode)
    {
        case MOTOR_MODE_CURRENT:  return "CURRENT";
        case MOTOR_MODE_VOLTAGE:  return "VOLTAGE";
        case MOTOR_MODE_VELOCITY: return "VELOCITY";
        case MOTOR_MODE_POSITION: return "POSITION";
        case MOTOR_MODE_MIT:      return "MIT";
        default:                  return "OFF";
    }
}

/** 定点毫单位，避免 newlib-nano 不支持 %f */
static long s1_milli(float v)
{
    if (!isfinite(v))
    {
        return 0L;
    }
    if (v > 2000000.0f)
    {
        v = 2000000.0f;
    }
    if (v < -2000000.0f)
    {
        v = -2000000.0f;
    }
    return (long)((v >= 0.0f) ? (v * 1000.0f + 0.5f) : (v * 1000.0f - 0.5f));
}

static const char *s1_dir_str(float dir)
{
    return (dir < 0.0f) ? "-1" : "+1";
}

/* ==========================================================================
 *  输出 / 日志
 * ========================================================================== */

static void s1_flush_now(void)
{
    uint8_t sent = 0U;

    if ((s_motor == NULL) || (s_cfg == NULL))
    {
        return;
    }

    switch (s_cfg->kind)
    {
        case MOTOR_KIND_DM4310:
            sent = motor_dm_flush();
            break;

        case MOTOR_KIND_GM6020:
        case MOTOR_KIND_M3508:
        case MOTOR_KIND_M2006:
            sent = motor_dji_flush();
            break;

        case MOTOR_KIND_DR_PD01:
            /* 大然：只在有租约时发 set_angle；空闲时不 flush（否则会发急停/重复指令） */
            if (s_active)
            {
                sent = motor_drrobot_flush();
            }
            break;

        default:
            break;
    }

    s_tx_frames += (uint32_t)sent;
}

/**
 * @brief 统一的 S1 日志：打印前后各补一帧，避免阻塞串口把 DM4310 的 10 ms CAN 超时饿死
 * @note  只接受整数格式；浮点量一律先用 s1_milli() 转成毫单位
 */
static void s1_log(const char *fmt, ...)
{
    char body[112];
    va_list ap;

    va_start(ap, fmt);
    (void)vsnprintf(body, sizeof(body), fmt, ap);
    va_end(ap);

    s1_flush_now();
    (void)log_printf(LOG_LVL_INFO, "s1", "%s", body);
    s_last_log_ms = HAL_GetTick();
    s1_flush_now();
}

static void s1_log_info(uint32_t now_ms)
{
    motor_state_t *st;
    long age = -1L;

    if ((s_motor == NULL) || (s_cfg == NULL))
    {
        s1_log("no motor registered");
        return;
    }

    st = &s_motor->state;
    if (st->primed)
    {
        age = (long)(uint32_t)(now_ms - st->last_rx_ms);
    }

    s1_log("st on=%u en=%u rx=%lu xe=%lu age=%ldms p=%+ldmrad v=%+ldmrad/s",
           (unsigned)(st->online ? 1U : 0U),
           (unsigned)(s_enabled ? 1U : 0U),
           (unsigned long)st->rx_count,
           (unsigned long)st->rx_err,
           age,
           s1_milli(st->pos_rad),
           s1_milli(st->vel_rad_s));

    s1_log("tq=%+ldmNm cur=%+ldmA T=%ldC ec=%u cmd=%+ldmrad tx=%lu",
           s1_milli(st->torque_nm),
           s1_milli(st->current_a),
           (long)st->temp_c,
           (unsigned)st->error_code,
           s1_milli(s_motor->cmd),
           (unsigned long)s_tx_frames);

    s1_log("raw[%lu,len=%u]: %02X %02X %02X %02X %02X %02X %02X %02X",
           (unsigned long)s_raw_count, (unsigned)s_raw_len,
           (unsigned)s_raw[0], (unsigned)s_raw[1], (unsigned)s_raw[2], (unsigned)s_raw[3],
           (unsigned)s_raw[4], (unsigned)s_raw[5], (unsigned)s_raw[6], (unsigned)s_raw[7]);
}

static void s1_log_help(void)
{
    s1_log("cmds: h help | i info | e enable(DM) | s stop | t<x> drive | j<x> jog rad | r recover(PD01)");
    s1_log("caps: DM|t|<=0.5Nm  GM|t|<=2V  DJI|t|<=0.5A  |j|<=0.15rad  lease=%ums/%ums",
           (unsigned)S1_LEASE_MS, (unsigned)S1_LEASE_POS_MS);
}

/* ==========================================================================
 *  停止 / 动作
 * ========================================================================== */

/**
 * @brief 立即把选中电机归零；返回之前是否存在有效输出/使能
 */
static bool s1_stop(const char *why)
{
    bool had_output = (s_active || s_enabled);
    bool was_enabled = s_enabled;

    /* 先清逻辑状态再发停止帧：这样后续 s1_log 里补帧不会又把旧目标发出去
     * （尤其是大然：s_active 为真时 flush 会重新发 set_angle）。 */
    s_active = false;
    s_lease_until_ms = 0U;
    s_enabled = false;

    if ((s_motor == NULL) || (s_cfg == NULL))
    {
        return false;
    }

    switch (s_cfg->kind)
    {
        case MOTOR_KIND_DM4310:
            /* 先写零力矩目标，再失能；即使失能帧没发出去，线超时和零力矩也保证不出力 */
            (void)motor_set_mit(s_motor, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
            if (was_enabled)
            {
                if (!motor_enable(s_motor, false))
                {
                    s1_log("warn: disable frame not queued");
                }
            }
            break;

        case MOTOR_KIND_DR_PD01:
            if (!motor_drrobot_estop(s_motor))
            {
                s1_log("warn: estop frame not queued");
            }
            /* 官方库：急停后电机进 IDLE + ERROR_ESTOP_REQUESTED，
             * 不再响应 set_angle；下次点动前必须发 r（clear_error + 闭环）。 */
            s_recover_needed = true;
            break;

        case MOTOR_KIND_GM6020:
        case MOTOR_KIND_M3508:
        case MOTOR_KIND_M2006:
            (void)motor_set(s_motor, 0.0f);
            break;

        default:
            break;
    }

    if (had_output)
    {
        s1_log("STOP: %s", why);
    }

    return had_output;
}

static bool s1_online(void)
{
    return ((s_motor != NULL) && s_motor->state.primed && s_motor->state.online);
}

static bool s1_pos_ready(void)
{
    return (s1_online() && s_motor->state.angle_init);
}

static int32_t s1_do_enable(void)
{
    if ((s_motor == NULL) || (s_cfg == NULL))
    {
        s1_log("refused: no motor registered");
        return S1_RC_REFUSED;
    }
    if (s_cfg->kind != MOTOR_KIND_DM4310)
    {
        s1_log("refused: enable only for DM4310 (use t/j)");
        return S1_RC_REFUSED;
    }
    if (s_enabled)
    {
        s1_log("already enabled");
        return S1_RC_OK;
    }
    if (!s1_online())
    {
        s1_log("refused: feedback not online");
        return S1_RC_REFUSED;
    }
    if (s_motor->state.error_code >= 8U)
    {
        /* DM4310 ERR：8 过压 / 9 欠压 / A 过流 / B MOS 过温 / C 线圈过温 / D 通讯丢失 / E 过载。
         * 实测上电未开 24V 时读到 ERR=9（欠压），必须先解决供电。 */
        s1_log("refused: DM fault ERR=0x%X (9=undervoltage, 8=overvoltage)",
               (unsigned)s_motor->state.error_code);
        return S1_RC_REFUSED;
    }

    /* 使能前先保证 MIT 零目标，防止上一次目标残留 */
    (void)motor_set_mit(s_motor, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
    if (!motor_enable(s_motor, true))
    {
        s1_log("enable tx failed");
        return S1_RC_ERR;
    }
    s_enabled = true;
    s_active = false;
    s1_log("enabled %s (zero-torque MIT)", s_cfg->name);
    return S1_RC_OK;
}

static int32_t s1_do_torque(float arg, uint32_t now_ms)
{
    float cap;
    const char *unit;
    bool ok;

    if ((s_motor == NULL) || (s_cfg == NULL))
    {
        s1_log("refused: no motor registered");
        return S1_RC_REFUSED;
    }
    if (s_cfg->kind == MOTOR_KIND_DR_PD01)
    {
        s1_log("refused: PD01 uses j (position mode)");
        return S1_RC_REFUSED;
    }
    if (!isfinite(arg))
    {
        s1_log("refused: non-finite arg");
        return S1_RC_REFUSED;
    }

    if (s_cfg->kind == MOTOR_KIND_DM4310)
    {
        cap = S1_DM_TORQUE_MAX_NM;
        unit = "Nm";
    }
    else if (s_cfg->kind == MOTOR_KIND_GM6020)
    {
        cap = S1_GM6020_VOLTAGE_MAX_V;
        unit = "V";
    }
    else
    {
        cap = S1_DJI_CURRENT_MAX_A;
        unit = "A";
    }

    if (fabsf(arg) > cap)
    {
        s1_log("refused: |t| > S1 cap %ldm%s", s1_milli(cap), unit);
        return S1_RC_REFUSED;
    }
    if (!s1_online())
    {
        s1_log("refused: feedback not online");
        return S1_RC_REFUSED;
    }
    if ((s_cfg->kind == MOTOR_KIND_DM4310) && (!s_enabled))
    {
        s1_log("refused: send e first");
        return S1_RC_REFUSED;
    }

    if (s_cfg->kind == MOTOR_KIND_DM4310)
    {
        /* 纯力矩：位置/速度/增益都 0，只留前馈力矩 */
        ok = motor_set_mit(s_motor, 0.0f, 0.0f, 0.0f, 0.0f, arg);
    }
    else
    {
        ok = motor_set(s_motor, arg);
    }

    if (!ok)
    {
        s1_log("set target failed");
        return S1_RC_ERR;
    }

    s_active = true;
    s_lease_until_ms = now_ms + S1_LEASE_MS;
    s1_log("apply t=%+ldm%s lease=%ums", s1_milli(arg), unit, (unsigned)S1_LEASE_MS);
    s1_flush_now();
    return S1_RC_OK;
}

static int32_t s1_do_jog(float arg, uint32_t now_ms)
{
    float target;
    bool ok;

    if ((s_motor == NULL) || (s_cfg == NULL))
    {
        s1_log("refused: no motor registered");
        return S1_RC_REFUSED;
    }
    if ((s_cfg->kind != MOTOR_KIND_DM4310) && (s_cfg->kind != MOTOR_KIND_DR_PD01))
    {
        s1_log("refused: jog only for DM4310 / PD01");
        return S1_RC_REFUSED;
    }
    if ((!isfinite(arg)) || (fabsf(arg) > S1_JOG_MAX_RAD))
    {
        s1_log("refused: |jog| > S1 cap %ldmrad", s1_milli(S1_JOG_MAX_RAD));
        return S1_RC_REFUSED;
    }
    if (!s1_pos_ready())
    {
        s1_log("refused: no valid position feedback yet");
        return S1_RC_REFUSED;
    }
    if ((s_cfg->kind == MOTOR_KIND_DR_PD01) && s_recover_needed)
    {
        s1_log("refused: PD01 is IDLE after estop; send r first");
        return S1_RC_REFUSED;
    }
    if ((s_cfg->kind == MOTOR_KIND_DM4310) && (!s_enabled))
    {
        s1_log("refused: send e first");
        return S1_RC_REFUSED;
    }

    target = s_motor->state.pos_rad + arg;

    if (s_cfg->kind == MOTOR_KIND_DM4310)
    {
        ok = motor_set_mit(s_motor, target, 0.0f, S1_DM_POS_KP, S1_DM_POS_KD, 0.0f);
    }
    else
    {
        ok = motor_set(s_motor, target);
    }

    if (!ok)
    {
        s1_log("set position target failed");
        return S1_RC_ERR;
    }

    s_active = true;
    s_lease_until_ms = now_ms + S1_LEASE_POS_MS;
    s1_log("jog %+ldmrad -> target=%+ldmrad cmd=%+ldmrad lease=%ums",
           s1_milli(arg), s1_milli(target), s1_milli(s_motor->cmd),
           (unsigned)S1_LEASE_POS_MS);
    s1_flush_now();
    return S1_RC_OK;
}

static int32_t s1_do_recover(void)
{
    if ((s_motor == NULL) || (s_cfg == NULL))
    {
        s1_log("refused: no motor registered");
        return S1_RC_REFUSED;
    }
    if (s_cfg->kind != MOTOR_KIND_DR_PD01)
    {
        s1_log("refused: recover is only for PD01");
        return S1_RC_REFUSED;
    }
    if (s_active)
    {
        s1_log("refused: stop first");
        return S1_RC_REFUSED;
    }
    if (!motor_drrobot_recover(s_motor))
    {
        s1_log("recover tx failed");
        return S1_RC_ERR;
    }
    s_recover_needed = false;
    s1_log("PD01 recover: clear_error(0x04) + AXIS_STATE=8 closed loop");
    return S1_RC_OK;
}

static int32_t s1_exec_op(uint32_t op, float arg, uint32_t now_ms)
{
    switch (op)
    {
        case S1_OP_HELP:
            s1_log_help();
            return S1_RC_OK;

        case S1_OP_INFO:
            s1_log_info(now_ms);
            return S1_RC_OK;

        case S1_OP_ENABLE:
            return s1_do_enable();

        case S1_OP_STOP:
            if (!s1_stop("manual"))
            {
                s1_log("STOP: outputs already zero");
            }
            return S1_RC_OK;

        case S1_OP_TORQUE:
            return s1_do_torque(arg, now_ms);

        case S1_OP_JOG:
            return s1_do_jog(arg, now_ms);

        case S1_OP_RECOVER:
            return s1_do_recover();

        default:
            s1_log("unknown op %lu", (unsigned long)op);
            return S1_RC_ERR;
    }
}

/* ==========================================================================
 *  文本命令
 * ========================================================================== */

static const char *s1_skip_spaces(const char *p)
{
    while ((*p == ' ') || (*p == '\t'))
    {
        p++;
    }
    return p;
}

/**
 * @brief 极简十进制浮点解析（支持正负号/小数点，不支持指数）
 */
static bool s1_parse_float(const char *s, float *out)
{
    float value = 0.0f;
    float scale = 0.1f;
    float sign = 1.0f;
    bool  digits = false;
    bool  dot = false;

    s = s1_skip_spaces(s);

    if ((*s == '+') || (*s == '-'))
    {
        if (*s == '-')
        {
            sign = -1.0f;
        }
        s++;
    }

    while (*s != '\0')
    {
        if ((*s >= '0') && (*s <= '9'))
        {
            if (!dot)
            {
                value = (value * 10.0f) + (float)(*s - '0');
            }
            else
            {
                value += ((float)(*s - '0')) * scale;
                scale *= 0.1f;
            }
            digits = true;
        }
        else if ((*s == '.') && (!dot))
        {
            dot = true;
        }
        else
        {
            break;
        }
        s++;
    }

    s = s1_skip_spaces(s);
    if ((!digits) || (*s != '\0'))
    {
        return false;
    }

    if (out != NULL)
    {
        *out = sign * value;
    }
    return true;
}

static void s1_handle_line(char *line, uint32_t now_ms)
{
    char cmd;
    const char *argstr;
    float arg = 0.0f;

    while ((*line == ' ') || (*line == '\t'))
    {
        line++;
    }
    if (*line == '\0')
    {
        return;
    }

    cmd = *line;
    if ((cmd >= 'A') && (cmd <= 'Z'))
    {
        cmd = (char)(cmd - 'A' + 'a');
    }
    argstr = s1_skip_spaces(line + 1);

    switch (cmd)
    {
        case 'h':
            (void)s1_exec_op(S1_OP_HELP, 0.0f, now_ms);
            break;

        case 'i':
            (void)s1_exec_op(S1_OP_INFO, 0.0f, now_ms);
            break;

        case 'e':
            (void)s1_exec_op(S1_OP_ENABLE, 0.0f, now_ms);
            break;

        case 's':
            (void)s1_exec_op(S1_OP_STOP, 0.0f, now_ms);
            break;

        case 't':
            if (!s1_parse_float(argstr, &arg))
            {
                s1_log("bad arg: t <value>");
                break;
            }
            (void)s1_exec_op(S1_OP_TORQUE, arg, now_ms);
            break;

        case 'j':
            if (!s1_parse_float(argstr, &arg))
            {
                s1_log("bad arg: j <delta_rad>");
                break;
            }
            (void)s1_exec_op(S1_OP_JOG, arg, now_ms);
            break;

        case 'r':
            (void)s1_exec_op(S1_OP_RECOVER, 0.0f, now_ms);
            break;

        default:
            s1_log("unknown cmd '%c' (h for help)", cmd);
            break;
    }
}

static void s1_uart_poll(uint32_t now_ms)
{
    uint16_t guard = 0U;

    while (guard < 32U)
    {
        uint32_t sr = USART1->SR;
        uint8_t  c;

        if ((sr & (USART_SR_RXNE | USART_SR_ORE | USART_SR_NE |
                   USART_SR_FE | USART_SR_PE)) == 0U)
        {
            break;
        }

        c = (uint8_t)(USART1->DR & 0xFFU);   /* 读 SR 后读 DR 清 RXNE/ORE */
        guard++;

        if ((sr & USART_SR_RXNE) == 0U)
        {
            continue;                        /* 仅错误标志，丢弃 */
        }

        if ((c == '\r') || (c == '\n'))
        {
            if (s_line_len > 0U)
            {
                s_line[s_line_len] = '\0';
                s_line_len = 0U;
                s1_handle_line(s_line, now_ms);
            }
        }
        else if ((c == '\b') || (c == 0x7FU))
        {
            if (s_line_len > 0U)
            {
                s_line_len--;
            }
        }
        else if ((c >= 0x20U) && (c < 0x7FU))
        {
            if (s_line_len < (S1_LINE_MAX - 1U))
            {
                s_line[s_line_len] = (char)c;
                s_line_len++;
            }
            else
            {
                s_line_len = 0U;
                s1_log("cmd line too long");
            }
        }
    }
}

static void s1_mailbox_poll(uint32_t now_ms)
{
    uint32_t seq = g_s1_mbox_seq;

    if ((seq == 0U) || (seq == s_last_mbox_seq))
    {
        return;
    }

    {
        uint32_t op  = g_s1_mbox_op;
        int32_t  arg_milli = g_s1_mbox_arg_milli;
        float    arg = (float)arg_milli / 1000.0f;
        int32_t  rc;

        s_last_mbox_seq = seq;
        rc = s1_exec_op(op, arg, now_ms);
        g_s1_mbox_result = rc;
        g_s1_mbox_ack = seq;
    }
}

/* ==========================================================================
 *  对外接口
 * ========================================================================== */

void s1_test_on_frame(uint8_t bus, uint16_t id, const uint8_t *data, uint8_t len)
{
    uint8_t n;
    uint8_t i;

    if ((s_cfg == NULL) || (data == NULL) || (bus != s_cfg->can_bus) || (id != s_cfg->fb_id))
    {
        return;
    }

    n = (len > 8U) ? 8U : len;
    for (i = 0U; i < 8U; i++)
    {
        s_raw[i] = (i < n) ? data[i] : 0U;
    }
    s_raw_len = n;
    s_raw_count++;
}

void s1_test_init(void)
{
    s_sel   = (uint8_t)(APP_S1_TEST_MOTOR - 1);
    s_motor = motor_config_motor((motor_cfg_id_t)s_sel);
    s_cfg   = motor_config_get((motor_cfg_id_t)s_sel);

    s_enabled = false;
    s_active = false;
    s_recover_needed = false;
    s_lease_until_ms = 0U;
    s_last_flush_ms = 0U;
    s_last_log_ms = 0U;
    s_tx_frames = 0U;
    s_line_len = 0U;
    s_last_mbox_seq = 0U;
    s_raw_len = 0U;
    s_raw_count = 0U;
    (void)memset(s_raw, 0, sizeof(s_raw));

    g_s1_mbox_seq = 0U;
    g_s1_mbox_op = 0U;
    g_s1_mbox_arg_milli = 0;
    g_s1_mbox_ack = 0U;
    g_s1_mbox_result = 0;

    if ((s_motor == NULL) || (s_cfg == NULL) || (s_motor->ops == NULL))
    {
        s_motor = NULL;
        s_cfg = NULL;
        s1_log("ERROR: selected motor is not registered");
        return;
    }

    s1_log("S1 sel=%u name=%s kind=%s bus=%u ctrl=0x%03X fb=0x%03X",
           (unsigned)APP_S1_TEST_MOTOR, s_cfg->name, s1_kind_name(s_cfg->kind),
           (unsigned)s_cfg->can_bus, (unsigned)s_cfg->ctrl_id, (unsigned)s_cfg->fb_id);
    s1_log("mode=%s dir=%s gear_x1000=%ld limit_milli=[%+ld,%+ld] timeout=%lums",
           s1_mode_name(s_cfg->mode), s1_dir_str(s_cfg->dir),
           s1_milli(s_cfg->gear_ratio), s1_milli(s_cfg->limit_min),
           s1_milli(s_cfg->limit_max), (unsigned long)s_cfg->timeout_ms);
    if (s_cfg->kind == MOTOR_KIND_DR_PD01)
    {
        s1_log("PD01: after estop/error send r (clear_error + closed loop) before jog");
    }
    s1_log("IDLE: no output until a command; send h for help");
}

void s1_test_poll(uint32_t now_ms)
{
    if ((s_motor == NULL) || (s_cfg == NULL))
    {
        return;
    }

    s1_uart_poll(now_ms);
    s1_mailbox_poll(now_ms);
}

void s1_test_tick(uint32_t now_ms)
{
    if ((s_motor == NULL) || (s_cfg == NULL))
    {
        return;
    }

    if (s_active || s_enabled)
    {
        motor_state_t *st = &s_motor->state;

        if (!s1_online())
        {
            (void)s1_stop("feedback offline");
        }
        else if (s_active && ((int32_t)(now_ms - s_lease_until_ms) >= 0))
        {
            (void)s1_stop("lease expired");
        }
        else if (s_active && (st->error_code >= 8U))
        {
            /* 0=失能、1=使能正常；>=8 才是故障（DM4310） */
            (void)s1_stop("driver fault");
        }
        else if (s_active && (st->temp_c > S1_MAX_TEMP_C))
        {
            (void)s1_stop("overtemp");
        }
        else
        {
            /* 仍然有效，继续下面发帧 */
        }
    }

    if ((uint32_t)(now_ms - s_last_flush_ms) >= S1_FLUSH_PERIOD_MS)
    {
        s_last_flush_ms = now_ms;
        s1_flush_now();
    }

    if (s_active && ((uint32_t)(now_ms - s_last_log_ms) >= S1_LOG_PERIOD_MS))
    {
        motor_state_t *st = &s_motor->state;

        s1_log("run p=%+ldmrad v=%+ldmrad/s tq=%+ldmNm cur=%+ldmA",
               s1_milli(st->pos_rad), s1_milli(st->vel_rad_s),
               s1_milli(st->torque_nm), s1_milli(st->current_a));
    }
}

#endif /* APP_S1_TEST_MOTOR */
