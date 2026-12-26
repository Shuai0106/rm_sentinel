/**
  ******************************************************************************
  * @file    main_app.c
  * @brief   应用层入口
  ******************************************************************************
  */
#include "main_app.h"

#include <math.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>

#include "board.h"
#include "build_info.h"
#include "can_drv.h"
#include "fault.h"
#include "log.h"
#include "main.h"
#include "motor_dji.h"
#include "motor_dm.h"
#include "motor_drrobot.h"
#include "motor_mgr.h"
#include "motor_config.h"
#include "pid.h"
#include "ramp.h"
#include "shoot.h"
#include "uart_drv.h"
#include "vision_proto.h"

/* S0 临时调试：上板验证 CAN1/CAN2 收帧链路用。
 * 置 1 时打印每路出现的新 ID、每 2 s 的取帧计数/丢帧计数，以及 ESR 变化。
 * 仅用于 S0 上板验证，不是正式功能；验证完置回 0。 */
#ifndef APP_CAN_DEBUG
#define APP_CAN_DEBUG           0
#endif

#if (APP_CAN_DEBUG == 1)
#include "can.h"
#endif

#undef  LOG_TAG
#define LOG_TAG "app"

/* 编译期为 1 时，启动后主动触发一次异常，用于验证 HardFault 现场是否正常。
 * 验证完请改回 0。 */
#ifndef APP_FAULT_SELFTEST
#define APP_FAULT_SELFTEST      0
#endif

/** 构建信息本体（内容来自 CMake 生成的 build_info.h） */
const build_info_t g_build_info =
{
    .version  = BUILD_VERSION_STR,
    .git_hash = BUILD_GIT_HASH,
    .board    = BUILD_BOARD,
    .epoch    = BUILD_EPOCH_STR,
};

void app_print_build_info(void)
{
    (void)log_printf(LOG_LVL_INFO, "app", "boot: %s %s %s",
                     g_build_info.version, g_build_info.git_hash, g_build_info.board);
}

#if (APP_FAULT_SELFTEST == 1)
/**
 * @brief 故意触发异常，用于验证故障现场输出
 * @note  读未映射的外设区地址 -> BusFault -> 打印 PC 后停机
 */
static void app_fault_selftest(void)
{
    LOG_W("fault selftest: 即将触发 BusFault（这是预期行为）");
    (void)*(volatile uint32_t *)0xE1000000UL;
}
#endif

#if (APP_CAN_DEBUG == 1)
#define APP_CAN_DBG_PERIOD_MS   2000U

typedef struct
{
    uint32_t rx_frames;   /* 主循环从 can_drv 队列取出的帧数 */
    uint16_t ids[8];      /* 记录出现过的不同 ID（用于对照 ID 表） */
    uint8_t  id_count;
    bool     id_overflow;
} app_can_dbg_bus_t;

static app_can_dbg_bus_t s_can_dbg[2];
static uint32_t s_can_dbg_last_ms;
static uint32_t s_can_dbg_last_esr1;
static uint32_t s_can_dbg_last_esr2;

static void app_can_dbg_init(void)
{
    s_can_dbg[0].rx_frames = 0U;
    s_can_dbg[0].id_count = 0U;
    s_can_dbg[0].id_overflow = false;
    s_can_dbg[1] = s_can_dbg[0];
    s_can_dbg_last_ms = HAL_GetTick();
    s_can_dbg_last_esr1 = 0U;
    s_can_dbg_last_esr2 = 0U;
}

static void app_can_dbg_on_frame(const can_rx_frame_t *f)
{
    app_can_dbg_bus_t *d;
    uint8_t i;

    if ((f->bus != 1U) && (f->bus != 2U))
    {
        return;
    }

    d = &s_can_dbg[f->bus - 1U];
    d->rx_frames++;

    for (i = 0U; i < d->id_count; i++)
    {
        if (d->ids[i] == f->id)
        {
            return;
        }
    }

    /* 每路出现新 ID 时打印一次，作为收到标准帧和对照 ID 表的直接证据 */
    if (d->id_count < (uint8_t)(sizeof(d->ids) / sizeof(d->ids[0])))
    {
        d->ids[d->id_count] = f->id;
        d->id_count++;
        LOG_I("can%u id=0x%03X len=%u",
              (unsigned)f->bus, (unsigned)f->id, (unsigned)f->len);
    }
    else if (!d->id_overflow)
    {
        d->id_overflow = true;
        LOG_W("can%u more ids not listed", (unsigned)f->bus);
    }
}

static void app_can_dbg_tick(uint32_t now_ms)
{
    uint32_t esr1;
    uint32_t esr2;

    esr1 = hcan1.Instance->ESR;
    esr2 = hcan2.Instance->ESR;

    /* 错误状态在两次周期打印之间发生变化时立即告警（LEC/TEC/REC 都看得到） */
    if ((esr1 != s_can_dbg_last_esr1) || (esr2 != s_can_dbg_last_esr2))
    {
        s_can_dbg_last_esr1 = esr1;
        s_can_dbg_last_esr2 = esr2;
        LOG_W("can esr1=0x%08lX esr2=0x%08lX",
              (unsigned long)esr1, (unsigned long)esr2);
    }

    if ((uint32_t)(now_ms - s_can_dbg_last_ms) < APP_CAN_DBG_PERIOD_MS)
    {
        return;
    }
    s_can_dbg_last_ms = now_ms;

    LOG_I("can rx1=%lu rx2=%lu drop=%lu esr1=0x%08lX esr2=0x%08lX",
          (unsigned long)s_can_dbg[0].rx_frames,
          (unsigned long)s_can_dbg[1].rx_frames,
          (unsigned long)can_drv_rx_drop_count(),
          (unsigned long)esr1,
          (unsigned long)esr2);
}
#endif /* APP_CAN_DEBUG */

/* ==========================================================================
 *  S3 发射链最小安全闸门 + 1 kHz 控制节拍
 *
 *  只作用于三个电机：fric_l / fric_r / feed。
 *  - 上电 DISARMED：每 1 ms 向这三个电机明确下发 0 电流。
 *  - 串口 arm 才进入 ARMED；arm 前要求三个电机都有反馈且在线、温度正常。
 *  - ARMED 中任一路掉线 / 过温 / 控制拍迟到 / 数据非法 -> TRIPPED（锁存），
 *    当拍电流清零，必须 clear 再 arm。
 *  - 只发 0x200 一帧（三个槽位），不碰小 YAW；小 YAW 由独立的 S2 单轴测试控制。
 * ========================================================================== */

#define CTRL_MAX_GAP_MS         1U      /**< 相邻控制拍间隔 >1 ms 判迟到 */
#define SHOOT_TEMP_LIMIT_C      80.0f   /**< 过温保护阈值 */
#define SHOOT_MOTOR_COUNT       3U
#define CMD_LINE_MAX            40U
#define TLM_PERIOD_MS           20U     /**< 50 Hz VOFA FireWater 遥测 */
#define GO_DEFAULT_FRIC_RAD_S   800.0f  /**< 摩擦轮真实角速度：约 7680rpm，理论初速约 22m/s（待实测） */
#define GO_DEFAULT_FEED_RAD_S   20.0f   /**< 8槽 ≈25.5发/s（30Hz 需 23.56） */

#define TRIP_USER     (1UL << 0)   /**< 串口 estop */
#define TRIP_OFFLINE  (1UL << 1)   /**< 从未收到反馈 / 反馈超时 */
#define TRIP_TEMP     (1UL << 2)   /**< 温度达到阈值 */
#define TRIP_LATE     (1UL << 3)   /**< 控制拍间隔 > 1 ms */
#define TRIP_DATA     (1UL << 4)   /**< 数据非法 / 未绑定 / PID 故障 */
#define TRIP_APPLY    (1UL << 5)   /**< motor_set 拒绝指令 */
#define TRIP_STALL    (1UL << 6)   /**< 拨弹堵转（高电流但速度≈0 持续超时） */

typedef enum
{
    SAFETY_DISARMED = 0,
    SAFETY_ARMED    = 1,
    SAFETY_TRIPPED  = 2,
} app_safety_state_t;

/* 故意不用 static：串口 stat 能看，SWD 也能按符号名直接读 */
volatile uint32_t g_ctrl_ticks    = 0U;   /**< 1 kHz 控制拍计数 */
volatile uint32_t g_gimbal_ticks  = 0U;   /**< S2 500 Hz 云台控制拍计数（遥测 gt 列） */
volatile uint32_t g_safety_state  = SAFETY_DISARMED;
volatile uint32_t g_trip_reasons  = 0U;
shoot_t           g_shoot;

static motor_t *s_shoot_motors[SHOOT_MOTOR_COUNT];
static uint32_t s_ctrl_last_ms = 0U;
static bool     s_ctrl_have_last = false;
static uint32_t s_feed_stall_ms = 0U;
static bool     s_unjam_active = false;
static uint32_t s_unjam_until_ms = 0U;

static char    s_cmd_line[CMD_LINE_MAX];
static uint8_t s_cmd_len = 0U;
static bool    s_cmd_overflow = false;

static char     s_tlm_buf[192];
static uint32_t s_tlm_last_ms = 0U;
static bool     s_tlm_started = false;

static char     s_gim_tlm_buf[192];
static uint32_t s_gim_tlm_last_ms = 0U;
static bool     s_gim_tlm_started = false;

static const char *safety_state_str(uint32_t state)
{
    switch (state)
    {
    case SAFETY_DISARMED: return "DISARMED";
    case SAFETY_ARMED:    return "ARMED";
    case SAFETY_TRIPPED:  return "TRIPPED";
    default:              return "?";
    }
}

static long to_milli(float v)
{
    if (!isfinite(v))
    {
        return 0;
    }
    return (long)((v >= 0.0f) ? (v * 1000.0f + 0.5f) : (v * 1000.0f - 0.5f));
}

/** 把三个 S3 电机的指令写 0（motor_set 失败也忽略，下一拍继续写） */
static void shoot_zero_apply(void)
{
    uint8_t i;

    for (i = 0U; i < SHOOT_MOTOR_COUNT; i++)
    {
        if (s_shoot_motors[i] != NULL)
        {
            (void)motor_set(s_shoot_motors[i], 0.0f);
        }
    }
}

/**
 * @brief 三个 S3 电机的健康检查
 * @return 触发位（TRIP_*）；0 表示健康
 */
static uint32_t shoot_health_reasons(void)
{
    uint32_t r = 0U;
    uint8_t  i;

    for (i = 0U; i < SHOOT_MOTOR_COUNT; i++)
    {
        const motor_t *m = s_shoot_motors[i];

        if ((m == NULL) || (m->ops == NULL))
        {
            r |= TRIP_DATA;
            continue;
        }
        if ((!m->state.primed) || (!m->state.online))
        {
            r |= TRIP_OFFLINE;
        }
        if ((!isfinite(m->state.pos_rad)) || (!isfinite(m->state.vel_rad_s)) ||
            (!isfinite(m->state.torque_nm)) || (!isfinite(m->state.current_a)) ||
            (!isfinite(m->state.temp_c)))
        {
            r |= TRIP_DATA;
        }
        /* M2006（C610）反馈没有温度字段，驱动固定填 0：不参与过温判断 */
        if ((m->kind != MOTOR_KIND_M2006) && (m->state.temp_c >= SHOOT_TEMP_LIMIT_C))
        {
            r |= TRIP_TEMP;
        }
    }

    return r;
}

/**
 * @brief 安全跳闸：仅在 ARMED 时生效；锁存原因、清控制器、立即写 0 指令
 */
static void safety_trip(uint32_t reasons)
{
    if (reasons == 0U)
    {
        return;
    }

    if (g_safety_state == SAFETY_ARMED)
    {
        g_trip_reasons = reasons;
        g_safety_state = SAFETY_TRIPPED;
        s_feed_stall_ms = 0U;
        shoot_reset(&g_shoot);
        shoot_zero_apply();
        LOG_E("safety: TRIP reasons=0x%lX -> zero, need clear+arm",
              (unsigned long)reasons);
    }
    else if (g_safety_state == SAFETY_TRIPPED)
    {
        g_trip_reasons |= reasons;
    }
    /* DISARMED 时忽略：上电初期电机还没反馈是正常的，不锁存 */
}

/**
 * @brief 1 kHz 控制拍：安全检查 -> 计算 -> 限幅下发 -> 发 0x200 一帧
 */
static void control_step(bool late)
{
    const motor_t *sel[SHOOT_MOTOR_COUNT];
    uint8_t        i;

    g_ctrl_ticks++;

    if (late && (g_safety_state == SAFETY_ARMED))
    {
        safety_trip(TRIP_LATE);
    }

    if (g_safety_state == SAFETY_ARMED)
    {
        uint32_t r = shoot_health_reasons();

        if (r != 0U)
        {
            safety_trip(r);
        }
        else if (!shoot_update(&g_shoot, s_ctrl_last_ms))
        {
            safety_trip(TRIP_DATA);
        }
        else
        {
            bool ok;

            ok  = motor_set(s_shoot_motors[0], g_shoot.out_fric_l_a);
            ok  = motor_set(s_shoot_motors[1], g_shoot.out_fric_r_a) && ok;
            ok  = motor_set(s_shoot_motors[2], g_shoot.out_feed_a)   && ok;

            if (!ok)
            {
                safety_trip(TRIP_APPLY);
            }
            else if ((g_shoot.feeding || g_shoot.manual_current_active) &&
                     (fabsf(g_shoot.out_feed_a) >= SHOOT_FEED_STALL_CURRENT_A) &&
                     (s_shoot_motors[2] != NULL) &&
                     (fabsf(s_shoot_motors[2]->state.vel_rad_s) < SHOOT_FEED_STALL_VEL_RAD_S))
            {
                s_feed_stall_ms++;
                if (s_feed_stall_ms >= SHOOT_FEED_STALL_MS)
                {
                    s_feed_stall_ms = 0U;
                    if (shoot_try_jam_recover(&g_shoot))
                    {
                        LOG_W("shoot: feed stall -> auto reverse/retry");
                    }
                    else
                    {
                        safety_trip(TRIP_STALL);
                    }
                }
            }
            else
            {
                s_feed_stall_ms = 0U;
            }
        }
    }

    if (g_safety_state != SAFETY_ARMED)
    {
        /* DISARMED / TRIPPED：每个 1 kHz 拍明确下发 0 电流 */
        s_feed_stall_ms = 0U;
        shoot_zero_apply();
    }

    for (i = 0U; i < SHOOT_MOTOR_COUNT; i++)
    {
        sel[i] = s_shoot_motors[i];
    }
    (void)motor_dji_flush_selected(sel, SHOOT_MOTOR_COUNT);
}

static bool ctrl_recent(uint32_t now_ms)
{
    return s_ctrl_have_last && ((uint32_t)(now_ms - s_ctrl_last_ms) <= CTRL_MAX_GAP_MS);
}

/* ==========================================================================
 *  S2 单轴云台测试（PITCH / 小 YAW，最小实现）
 *
 *  与 S3 发射链的安全状态机独立：云台只在收到 p / y / aim 命令后才动作。
 *  共同：目标相对零位（首次 p/y 或 gzero 标定）；PITCH 初始包络 ±90°、
 *        YAW 软件上限 ±3600°（滑环无限位，仅防失控）、8°/s 斜坡、
 *        过温/掉线/跟随误差自动停、gstop 立即停。
 *  PITCH：大然位置模式 set_angle（0x19），2 ms 一帧；停 = estop，
 *         再次 p 时先 recover，等 250 ms 再开始发 set_angle。
 *  小 YAW：GM6020 0x1FE 电流模式，外部 位置P -> 速度PI -> 电流（初始 ±0.6A），
 *         2 ms 一帧；停 = 0A（只要发过 0x1FE，就持续发 0A 帧，避免残留指令）。
 *  倾角补偿（2026-12-24 确认）：小 YAW 轴在前后平面内向后倾 β=12°，
 *  gzero 把当前（前向+水平）姿态记为世界零位并写入 Flash；上电自动恢复；
 *  aim <yaw> <pitch> 按
 *  v'=R_y(β)v 反算 yaw 关节角 / PITCH 关节角。PITCH=0 的机械零位按
 *  大然自身反馈，gzero 之后以水平姿态为零。
 * ========================================================================== */
#define S2_TICK_MS                  2U
#define S2_TLM_PERIOD_MS            10U      /* 云台 VOFA 遥测 100 Hz（shoot 非 ARMED 时） */
#define S2_TEMP_LIMIT_C             70.0f
#define S2_TEMP_TRIP_MS             500U     /* 温度≥70°C需持续500ms才停；单帧119°C毛刺不再立即锁死 */
#define S2_PITCH_RAMP_DEG_S         80.0f    /* bbf50b9 稳定后提速：PITCH 内部位置环跟踪很好，先 8->20deg/s */
#define S2_YAW_RAMP_DEG_S           1000.0f    /* YAW eea4fc7 8deg/s 已稳；先 1.5 倍到 12deg/s 观察 */
#define S2_PITCH_RAMP_DEG_PER_TICK  (S2_PITCH_RAMP_DEG_S * ((float)S2_TICK_MS / 1000.0f))
#define S2_YAW_RAMP_DEG_PER_TICK    (S2_YAW_RAMP_DEG_S * ((float)S2_TICK_MS / 1000.0f))
#define S2_PITCH_LIMIT_DEG          90.0f
#define S2_YAW_LIMIT_DEG            3600.0f   /* 滑环无限制；软件防失控上限 ±10 圈 */
#define S2_PITCH_RECOVER_MS         250U
#define S2_FOLLOW_ERR_DEG           6.0f
#define S2_FOLLOW_ERR_MS            500U
#define S2_YAW_RAMP_ERR_DEG         12.0f
#define S2_YAW_RAMP_ERR_MS          1000U  /* 12°/s 提速后起步瞬时滞后会 >12° 约0.5s 后开始回落；500ms 会误停，改1s */

/* 2026-12-24 22:39 录波（fc55690，30/45deg/s）：YAW30°成功，+54.7°→0用1.82s斜坡、约3s到<0.5°；
 * yerr max7.75°、ycmd max326mA、yint -71mA，无振荡但仍不够快。
 * PITCH45°出现抖动：perr max1.76°、pvel±153°/s、ptq1.8N·m → PITCH回退30°/s（perr≤0.87°那档）。
 * YAW再进一档（新估速下首次到Kp6）：Kp_pos 4.5->6.0、Kp_vel 0.9->1.2、YAW斜坡30->45°/s；
 * vmax保持0.9rad/s（52°/s）；限流1.0A、Ki0.8/积分限幅0.4A、重力FF0.20A、斜坡FF0.05A不变。
 * 这相当于此前旧反馈bff033e的Kp6/1.2/45°，但现在是位置窗口估速+1A限流。 */
#define S2_YAW_POS_KP               10.0f
#define S2_YAW_VEL_MAX_RAD_S        15.0f
#define S2_YAW_VEL_KP               1.6f
#define S2_YAW_VEL_KI               0.8f
#define S2_YAW_CUR_MAX_A            1.2f
#define S2_YAW_INTEGRAL_MAX_A       0.4f
#define S2_YAW_GRAV_A               0.20f   /* 重力前馈：I = -GRAV_A*sin(yaw_rel)；后倾12°带来的随角度变化的重力力矩 */
#define S2_YAW_FF_A                 0.05f   /* 斜坡摩擦前馈（在重力前馈之上的小量） */
#define S2_YAW_POS_DEADBAND_RAD     0.0015f
#define S2_YAW_VEL_DEADBAND_RAD_S   0.01f
#define S2_YAW_VEL_HIST_N           25U     /* 位置窗口估速：25个2ms采样，跨度48ms；分辨率≈0.9deg/s */

#define S2_RAD_TO_DEG               57.2957795131f
#define S2_DEG_TO_RAD               0.01745329252f
#define S2_PI                       3.14159265359f
#define S2_TWO_PI                   6.28318530718f
#define S2_BASE_TILT_DEG            12.0f
#define S2_BASE_TILT_RAD            (S2_BASE_TILT_DEG * S2_DEG_TO_RAD)

typedef struct
{
    bool     active;
    bool     recovering;
    uint32_t recover_at_ms;
    bool     zero_valid;
    float    zero_rad;
    float    target_deg;
    float    ramp_deg;
    uint32_t follow_err_ms;
} s2_pitch_ctrl_t;

typedef struct
{
    bool     active;
    bool     live;
    bool     zero_valid;
    float    zero_rad;
    float    target_deg;
    float    ramp_deg;
    uint32_t follow_err_ms;
    bool     vel_hist_ready;
    uint32_t vel_hist_idx;
    float    vel_hist[S2_YAW_VEL_HIST_N];
    float    vel_est_rad_s;
    pid_t    vel_pid;
} s2_yaw_ctrl_t;

static motor_t         *s_gimbal_pitch = NULL;
static motor_t         *s_gimbal_yaw   = NULL;
static s2_pitch_ctrl_t  s_s2_pitch;
static s2_yaw_ctrl_t    s_s2_yaw;
static uint32_t         s_s2_pitch_over_temp_ms = 0U;
static uint32_t         s_s2_yaw_over_temp_ms = 0U;
static bool             s_dr_wait_active = false;
static uint16_t         s_dr_wait_addr = 0U;
static uint32_t         s_dr_wait_ms = 0U;
static uint32_t         s_dr_save_until_ms = 0U;
static uint32_t         s_gimbal_last_ms = 0U;
static bool             s_gimbal_have_last = false;
static bool             s_world_zero_valid = false;
static bool             s_sine_active = false;
static uint8_t          s_sine_axis = 0U;        /* 0=PITCH, 1=YAW */
static float            s_sine_amp_deg = 0.0f;
static float            s_sine_freq_hz = 0.0f;
static float            s_sine_center_deg = 0.0f;
static uint32_t         s_sine_start_ms = 0U;
static uint32_t         s_sine_dur_ms = 0U;

/* 27AutoAim_ws 二进制视觉链路：与文本命令复用 USART1 的同一字节流。
 * 收到第一条合法 17B 下发帧后链路激活：停发 VOFA 文本遥测，改为 100Hz 发
 * 13B 反馈；文本命令仍可用（vision off 可退出并恢复 VOFA 遥测）。 */
#define S2_VISION_FB_PERIOD_MS      10U
static bool     s_vision_link_active = false;
static uint32_t s_vision_cmd_ok = 0U;
static uint32_t s_vision_cmd_bad = 0U;
static uint32_t s_vision_targets = 0U;
static uint32_t s_vision_holds = 0U;
static uint32_t s_vision_warn_ms = 0U;
static bool     s_vision_warned = false;
static bool     s_vision_fb_started = false;
static uint32_t s_vision_fb_last_ms = 0U;
static uint8_t  s_vision_rx_buf[VISION_CMD_FRAME_LEN];
static uint8_t  s_vision_rx_have = 0U;
static uint8_t  s_vision_rx_expect = 0U;

/* gzero 的世界零位存到内部 Flash 最后 128 KB 扇区（sector 11，地址 0x080E0000）；
 * 上电后用 GM6020 单圈绝对 raw 与大然绝对角恢复零位，不用每次重新标定。
 * 该扇区不参与链接，代码当前约 55 KB，远小于 0xE0000。 */
#define S2_CAL_ADDR                 0x080E0000UL
#define S2_CAL_MAGIC                0x53324341UL   /* "S2CA" */
#define S2_CAL_VERSION              1U
#define S2_YAW_ENC_COUNTS           8192.0f

typedef struct
{
    uint32_t magic;
    uint32_t version;
    uint32_t pitch_zero_bits;   /* float：gzero 时大然 pos_rad（绝对角） */
    uint32_t yaw_zero_raw;      /* GM6020 原始编码器 0..8191 */
    uint32_t checksum;
} s2_cal_record_t;

static bool     s_restore_pending = false;
static float    s_saved_pitch_zero_rad = 0.0f;
static uint32_t s_saved_yaw_zero_raw = 0U;

static bool parse_float_value(const char *s, float *out);

static float s2_clamp(float v, float lo, float hi)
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

static const char *s2_axis_problem(const motor_t *m)
{
    if ((m == NULL) || (m->ops == NULL))
    {
        return "no motor";
    }
    if ((!m->state.primed) || (!m->state.online))
    {
        return "offline";
    }
    if ((!isfinite(m->state.pos_rad)) || (!isfinite(m->state.vel_rad_s)) ||
        (!isfinite(m->state.temp_c)))
    {
        return "bad data";
    }
    if (m->state.temp_c >= S2_TEMP_LIMIT_C)
    {
        uint32_t *tp = NULL;
        if (m == s_gimbal_pitch)
        {
            tp = &s_s2_pitch_over_temp_ms;
        }
        else if (m == s_gimbal_yaw)
        {
            tp = &s_s2_yaw_over_temp_ms;
        }
        if (tp == NULL)
        {
            return "over temp";
        }
        if (*tp < S2_TEMP_TRIP_MS)
        {
            *tp += S2_TICK_MS;
        }
        if (*tp >= S2_TEMP_TRIP_MS)
        {
            return "over temp";
        }
    }
    else if (m == s_gimbal_pitch)
    {
        s_s2_pitch_over_temp_ms = 0U;
    }
    else if (m == s_gimbal_yaw)
    {
        s_s2_yaw_over_temp_ms = 0U;
    }
    return NULL;
}

static bool s2_pitch_stop(const char *why)
{
    if (!s_s2_pitch.active)
    {
        return false;
    }
    if (s_gimbal_pitch != NULL)
    {
        (void)motor_drrobot_estop(s_gimbal_pitch);
    }
    s_s2_pitch.active = false;
    s_s2_pitch.recovering = false;
    s_s2_pitch.follow_err_ms = 0U;
    LOG_W("pitch: stop (%s) -> estop; p again=recover", why);
    return true;
}

static bool s2_yaw_stop(const char *why)
{
    if (!s_s2_yaw.active)
    {
        return false;
    }
    s_s2_yaw.active = false;
    s_s2_yaw.follow_err_ms = 0U;
    s_s2_yaw.vel_hist_ready = false;
    s_s2_yaw.vel_est_rad_s = 0.0f;
    if (s_gimbal_yaw != NULL)
    {
        (void)motor_set(s_gimbal_yaw, 0.0f);
        s_gimbal_yaw->cmd = 0.0f;   /* 即使 motor_set 失败也要确保下一帧是 0A */
    }
    pid_reset(&s_s2_yaw.vel_pid);
    LOG_W("yaw: stop (%s) -> 0A", why);
    return true;
}

static bool gimbal_stop_all(const char *why)
{
    bool any = false;

    if (s2_pitch_stop(why))
    {
        any = true;
    }
    if (s2_yaw_stop(why))
    {
        any = true;
    }
    return any;
}

static bool s2_pitch_set_target(float deg, uint32_t now_ms, bool quiet)
{
    float       actual_deg;
    const char *problem = s2_axis_problem(s_gimbal_pitch);

    if (problem != NULL)
    {
        LOG_W("p: pitch not ready (%s)", problem);
        return false;
    }
    if (!s_s2_pitch.zero_valid)
    {
        s_s2_pitch.zero_rad = s_gimbal_pitch->state.pos_rad;
        s_s2_pitch.zero_valid = true;
        LOG_I("pitch: zero = %ld mrad (current)", to_milli(s_s2_pitch.zero_rad));
    }
    s_s2_pitch.target_deg = deg;
    actual_deg = (s_gimbal_pitch->state.pos_rad - s_s2_pitch.zero_rad) * S2_RAD_TO_DEG;

    if (!s_s2_pitch.active)
    {
        s_s2_pitch.ramp_deg = actual_deg;
        s_s2_pitch.follow_err_ms = 0U;
        s_s2_pitch.recovering = true;
        s_s2_pitch.recover_at_ms = now_ms + S2_PITCH_RECOVER_MS;
        s_s2_pitch.active = true;
        if (!motor_drrobot_recover(s_gimbal_pitch))
        {
            s_s2_pitch.active = false;
            s_s2_pitch.recovering = false;
            LOG_W("p: recover tx failed");
            return false;
        }
        LOG_I("p: tgt=%ldmdeg from=%ldmdeg recover=%ums",
              to_milli(deg), to_milli(actual_deg), (unsigned)S2_PITCH_RECOVER_MS);
    }
    else if (!quiet)
    {
        LOG_I("p: tgt=%ldmdeg ramp=%ldmdeg",
              to_milli(deg), to_milli(s_s2_pitch.ramp_deg));
    }
    return true;
}

static bool s2_yaw_set_target(float deg, bool quiet)
{
    float       actual_deg;
    const char *problem = s2_axis_problem(s_gimbal_yaw);

    if (problem != NULL)
    {
        LOG_W("y: yaw not ready (%s)", problem);
        return false;
    }
    if (!s_s2_yaw.zero_valid)
    {
        s_s2_yaw.zero_rad = s_gimbal_yaw->state.pos_rad;
        s_s2_yaw.zero_valid = true;
        LOG_I("yaw: zero = %ld mrad (current)", to_milli(s_s2_yaw.zero_rad));
    }
    s_s2_yaw.target_deg = deg;
    actual_deg = (s_gimbal_yaw->state.pos_rad - s_s2_yaw.zero_rad) * S2_RAD_TO_DEG;

    if (!s_s2_yaw.active)
    {
        s_s2_yaw.ramp_deg = actual_deg;
        s_s2_yaw.follow_err_ms = 0U;
        s_s2_yaw.vel_hist_ready = false;
        s_s2_yaw.vel_est_rad_s = 0.0f;
        pid_reset(&s_s2_yaw.vel_pid);
        s_s2_yaw.active = true;
        s_s2_yaw.live = true;
        LOG_I("y: tgt=%ldmdeg from=%ldmdeg",
              to_milli(deg), to_milli(actual_deg));
    }
    else if (!quiet)
    {
        LOG_I("y: tgt=%ldmdeg ramp=%ldmdeg",
              to_milli(deg), to_milli(s_s2_yaw.ramp_deg));
    }
    return true;
}

static void cmd_pitch(const char *arg, uint32_t now_ms)
{
    float deg;

    if ((arg == NULL) || (!parse_float_value(arg, &deg)) ||
        (fabsf(deg) > S2_PITCH_LIMIT_DEG))
    {
        LOG_W("p: need -%ld..%ld deg",
              (long)S2_PITCH_LIMIT_DEG, (long)S2_PITCH_LIMIT_DEG);
        return;
    }
    (void)s2_pitch_set_target(deg, now_ms, false);
}

static void cmd_yaw(const char *arg)
{
    float deg;

    if ((arg == NULL) || (!parse_float_value(arg, &deg)) ||
        (fabsf(deg) > S2_YAW_LIMIT_DEG))
    {
        LOG_W("y: need -%ld..%ld deg",
              (long)S2_YAW_LIMIT_DEG, (long)S2_YAW_LIMIT_DEG);
        return;
    }
    (void)s2_yaw_set_target(deg, false);
}

/** 解析两个以空格分隔的 float；会原地把第一个 token 末尾改成 '\0' */
static bool parse_two_floats(char *s, float *a, float *b)
{
    char *p = s;
    char *first;

    if ((s == NULL) || (a == NULL) || (b == NULL))
    {
        return false;
    }
    while ((*p == ' ') || (*p == '\t'))
    {
        p++;
    }
    first = p;
    while ((*p != '\0') && (*p != ' ') && (*p != '\t'))
    {
        p++;
    }
    if (*p != '\0')
    {
        *p = '\0';
        p++;
    }
    while ((*p == ' ') || (*p == '\t'))
    {
        p++;
    }
    if (*p == '\0')
    {
        return false;
    }
    return parse_float_value(first, a) && parse_float_value(p, b);
}

/** 解析三个空格分隔的 float（会原地切 token）；给 sine 测试命令用 */
static bool parse_three_floats(char *s, float *a, float *b, float *c)
{
    char *p = s;
    char *tok;
    int   i;
    float *out[3];

    if ((s == NULL) || (a == NULL) || (b == NULL) || (c == NULL))
    {
        return false;
    }
    out[0] = a;
    out[1] = b;
    out[2] = c;
    for (i = 0; i < 3; i++)
    {
        while ((*p == ' ') || (*p == '\t'))
        {
            p++;
        }
        if (*p == '\0')
        {
            return false;
        }
        tok = p;
        while ((*p != '\0') && (*p != ' ') && (*p != '\t'))
        {
            p++;
        }
        if (*p != '\0')
        {
            *p = '\0';
            p++;
        }
        if (!parse_float_value(tok, out[i]))
        {
            return false;
        }
    }
    return true;
}

static uint32_t s2_float_to_bits(float f)
{
    uint32_t u;

    (void)memcpy(&u, &f, sizeof(u));
    return u;
}

static float s2_bits_to_float(uint32_t u)
{
    float f;

    (void)memcpy(&f, &u, sizeof(f));
    return f;
}

static uint32_t s2_cal_checksum(uint32_t magic, uint32_t version,
                                uint32_t pitch_bits, uint32_t yaw_raw)
{
    return 0xA5C35A3CUL ^ magic ^ version ^ pitch_bits ^ yaw_raw;
}

static bool s2_cal_load(float *pitch_zero_rad, uint16_t *yaw_zero_raw)
{
    s2_cal_record_t rec;
    float           pz;

    if ((pitch_zero_rad == NULL) || (yaw_zero_raw == NULL))
    {
        return false;
    }
    (void)memcpy(&rec, (const void *)S2_CAL_ADDR, sizeof(rec));
    if ((rec.magic != S2_CAL_MAGIC) || (rec.version != S2_CAL_VERSION) ||
        (rec.yaw_zero_raw >= 8192U) ||
        (rec.checksum != s2_cal_checksum(rec.magic, rec.version,
                                         rec.pitch_zero_bits, rec.yaw_zero_raw)))
    {
        return false;
    }
    pz = s2_bits_to_float(rec.pitch_zero_bits);
    if ((!isfinite(pz)) || (fabsf(pz) > 12.7f))
    {
        return false;
    }
    *pitch_zero_rad = pz;
    *yaw_zero_raw = (uint16_t)rec.yaw_zero_raw;
    return true;
}

static bool s2_cal_save(float pitch_zero_rad, uint32_t yaw_zero_raw)
{
    s2_cal_record_t rec;
    s2_cal_record_t rd;
    FLASH_EraseInitTypeDef erase;
    uint32_t sector_error = 0U;
    uint32_t i;
    HAL_StatusTypeDef st;

    if ((!isfinite(pitch_zero_rad)) || (yaw_zero_raw >= 8192U))
    {
        return false;
    }
    (void)memset(&rec, 0, sizeof(rec));
    rec.magic = S2_CAL_MAGIC;
    rec.version = S2_CAL_VERSION;
    rec.pitch_zero_bits = s2_float_to_bits(pitch_zero_rad);
    rec.yaw_zero_raw = yaw_zero_raw;
    rec.checksum = s2_cal_checksum(rec.magic, rec.version,
                                   rec.pitch_zero_bits, rec.yaw_zero_raw);

    HAL_FLASH_Unlock();
    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_EOP | FLASH_FLAG_OPERR | FLASH_FLAG_WRPERR |
                           FLASH_FLAG_PGAERR | FLASH_FLAG_PGPERR | FLASH_FLAG_PGSERR);
    erase.TypeErase = FLASH_TYPEERASE_SECTORS;
    erase.Banks = FLASH_BANK_1;
    erase.Sector = FLASH_SECTOR_11;
    erase.NbSectors = 1U;
    erase.VoltageRange = FLASH_VOLTAGE_RANGE_3;
    st = HAL_FLASHEx_Erase(&erase, &sector_error);
    if (st == HAL_OK)
    {
        for (i = 0U; i < (uint32_t)(sizeof(rec) / sizeof(uint32_t)); i++)
        {
            uint32_t word;

            (void)memcpy(&word,
                         ((const uint8_t *)&rec) + (i * sizeof(uint32_t)),
                         sizeof(word));
            if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD,
                                  S2_CAL_ADDR + (i * sizeof(uint32_t)),
                                  (uint64_t)word) != HAL_OK)
            {
                st = HAL_ERROR;
                break;
            }
        }
    }
    HAL_FLASH_Lock();

    if (st != HAL_OK)
    {
        return false;
    }
    (void)memcpy(&rd, (const void *)S2_CAL_ADDR, sizeof(rd));
    return (memcmp(&rd, &rec, sizeof(rec)) == 0);
}

/**
 * @brief Flash 零位恢复：等两轴反馈到后，用保存的 PITCH 绝对角与 YAW raw 算 zero_rad
 */
static void s2_restore_zero_task(void)
{
    float d_pitch;
    float raw_diff_rad;

    if (!s_restore_pending)
    {
        return;
    }
    if ((s_gimbal_pitch == NULL) || (s_gimbal_yaw == NULL))
    {
        s_restore_pending = false;
        return;
    }
    /* 必须用与 set_target 相同的就绪判据（primed/online/pos/vel/temp都有效）：
     * 之前只查 primed+pos，导致上电自动保持只启动了YAW，s2_pitch_set_target 返回 bad data，
     * PITCH不再出力，YAW拖着重负载跑→follow err。等两轴都 ready 再一起开始保持。 */
    if ((!s_gimbal_pitch->state.primed) || (!s_gimbal_yaw->state.primed) ||
        (s2_axis_problem(s_gimbal_pitch) != NULL) ||
        (s2_axis_problem(s_gimbal_yaw) != NULL))
    {
        return;
    }

    /* PITCH：大然反馈为驱动器的绝对角；按最短 2π 差对齐（行程 ±90° 内无歧义） */
    d_pitch = s_gimbal_pitch->state.pos_rad - s_saved_pitch_zero_rad;
    while (d_pitch > S2_PI)
    {
        d_pitch -= S2_TWO_PI;
    }
    while (d_pitch < -S2_PI)
    {
        d_pitch += S2_TWO_PI;
    }
    s_s2_pitch.zero_rad = s_gimbal_pitch->state.pos_rad - d_pitch;
    s_s2_pitch.zero_valid = true;
    s_s2_pitch.target_deg = 0.0f;
    s_s2_pitch.ramp_deg = 0.0f;
    s_s2_pitch.follow_err_ms = 0U;

    /* YAW：GM6020 单圈绝对 raw（0..8191）恢复方向；多圈/滑环只用到 mod 360 */
    raw_diff_rad = (float)((int32_t)s_gimbal_yaw->state.raw_pos -
                           (int32_t)s_saved_yaw_zero_raw) *
                   (S2_TWO_PI / S2_YAW_ENC_COUNTS);
    while (raw_diff_rad > S2_PI)
    {
        raw_diff_rad -= S2_TWO_PI;
    }
    while (raw_diff_rad < -S2_PI)
    {
        raw_diff_rad += S2_TWO_PI;
    }
    s_s2_yaw.zero_rad = s_gimbal_yaw->state.pos_rad -
                        (s_gimbal_yaw->dir * raw_diff_rad /
                         s_gimbal_yaw->gear_ratio);
    s_s2_yaw.zero_valid = true;
    s_s2_yaw.target_deg = 0.0f;
    s_s2_yaw.ramp_deg = 0.0f;
    s_s2_yaw.follow_err_ms = 0U;
    pid_reset(&s_s2_yaw.vel_pid);

    s_world_zero_valid = true;
    s_restore_pending = false;
    LOG_I("gzero: restored flash zero (p=%ld y=%ld mrad)",
          to_milli(s_s2_pitch.zero_rad), to_milli(s_s2_yaw.zero_rad));

    /* 上电恢复后直接进入零位保持，避免电源接通后 PITCH 因无力矩而垂落 */
    (void)s2_yaw_set_target(0.0f, false);
    (void)s2_pitch_set_target(0.0f, HAL_GetTick(), false);
}

/**
 * @brief 标定“世界零位”：当前小 YAW 指向机器人正前方、PITCH 使枪管/相机水平
 * @note  当前反馈位置记为两轴零位，同时存 Flash（上电自动恢复）。写 Flash 前
 *        会停两轴且要求 shoot 非 ARMED（Flash 擦写阻塞主循环约 1 s）。
 *        12° 倾角补偿由 aim 命令在关节角计算里处理。
 */
static void cmd_gzero(void)
{
    const char *problem;
    uint32_t yaw_raw;

    if (g_safety_state == SAFETY_ARMED)
    {
        LOG_W("gzero: shoot ARMED, send stop/disarm first");
        return;
    }
    problem = s2_axis_problem(s_gimbal_pitch);
    if (problem != NULL)
    {
        LOG_W("gzero: pitch not ready (%s)", problem);
        return;
    }
    problem = s2_axis_problem(s_gimbal_yaw);
    if (problem != NULL)
    {
        LOG_W("gzero: yaw not ready (%s)", problem);
        return;
    }
    yaw_raw = (uint32_t)s_gimbal_yaw->state.raw_pos;
    if (yaw_raw >= 8192U)
    {
        LOG_W("gzero: bad yaw raw %lu", (unsigned long)yaw_raw);
        return;
    }

    /* 写 Flash 会阻塞主循环约 0.5~1 s，必须先停两轴，且 shoot 不能 ARMED */
    (void)gimbal_stop_all("gzero");

    s_s2_pitch.zero_rad = s_gimbal_pitch->state.pos_rad;
    s_s2_pitch.zero_valid = true;
    s_s2_pitch.target_deg = 0.0f;
    s_s2_pitch.ramp_deg = 0.0f;
    s_s2_pitch.follow_err_ms = 0U;

    s_s2_yaw.zero_rad = s_gimbal_yaw->state.pos_rad;
    s_s2_yaw.zero_valid = true;
    s_s2_yaw.target_deg = 0.0f;
    s_s2_yaw.ramp_deg = 0.0f;
    s_s2_yaw.follow_err_ms = 0U;
    pid_reset(&s_s2_yaw.vel_pid);

    s_world_zero_valid = true;
    LOG_I("gzero: yaw0=%ld pitch0=%ld mrad (world zero)",
          to_milli(s_s2_yaw.zero_rad), to_milli(s_s2_pitch.zero_rad));
    if (s2_cal_save(s_s2_pitch.zero_rad, yaw_raw))
    {
        LOG_I("gzero: saved to flash (raw=%lu)", (unsigned long)yaw_raw);
    }
    else
    {
        LOG_W("gzero: flash save FAILED (RAM zero valid only)");
    }

    /* 写 Flash 期间已停两轴；保存完立即回到零位保持（否则 PITCH 会因无力矩垂落） */
    (void)s2_yaw_set_target(0.0f, false);
    (void)s2_pitch_set_target(0.0f, HAL_GetTick(), false);
}

/**
 * @brief 世界/机器人坐标目标 -> 关节角（固定基座后倾 12° 补偿）
 * @param yaw_deg yaw 世界角（度），正=左
 * @param pitch_deg pitch 世界角（度），正=上（相对 gzero 的水平前向）
 * @param quiet true 时不打逐帧 INFO/拒绝原因（视觉流用；首次启动仍打日志）
 *
 * 坐标：x 前, y 左, z 上；v=(cosε cosψ, cosε sinψ, sinε)；v'=R_y(β) v
 *       yaw 关节 θ=atan2(v'_y, v'_x)；pitch 关节 = asin(v'_z) + β
 *       （gzero 把水平前向定义为两轴 0；β=12°）
 * 取离当前 yaw 最近的解，所以跨 ±180° 连续跟踪不会绕远路。
 * @return 两轴目标均已下达为 true；未标定/未就绪/超限为 false
 */
static bool s2_aim_world(float yaw_deg, float pitch_deg, uint32_t now_ms, bool quiet)
{
    float yr;
    float pr;
    float vx;
    float vy;
    float vz;
    float sb;
    float cb;
    float vpx;
    float vpy;
    float vpz;
    float delta_rad;
    float yaw_joint_rad;
    float yaw_joint_deg;
    float pitch_joint_deg;
    float cur_yaw_rad;
    const char *problem;

    if ((!isfinite(yaw_deg)) || (!isfinite(pitch_deg)) ||
        (fabsf(pitch_deg) > 89.0f))
    {
        if (!quiet)
        {
            LOG_W("aim: pitch must be -89..89 deg");
        }
        return false;
    }
    if (!s_world_zero_valid)
    {
        if (!quiet)
        {
            LOG_W("aim: send gzero first (forward+level pose)");
        }
        return false;
    }
    problem = s2_axis_problem(s_gimbal_pitch);
    if (problem != NULL)
    {
        if (!quiet)
        {
            LOG_W("aim: pitch not ready (%s)", problem);
        }
        return false;
    }
    problem = s2_axis_problem(s_gimbal_yaw);
    if (problem != NULL)
    {
        if (!quiet)
        {
            LOG_W("aim: yaw not ready (%s)", problem);
        }
        return false;
    }

    yr = yaw_deg * S2_DEG_TO_RAD;
    pr = pitch_deg * S2_DEG_TO_RAD;
    vx = cosf(pr) * cosf(yr);
    vy = cosf(pr) * sinf(yr);
    vz = sinf(pr);
    sb = sinf(S2_BASE_TILT_RAD);
    cb = cosf(S2_BASE_TILT_RAD);
    vpx = cb * vx + sb * vz;
    vpy = vy;
    vpz = s2_clamp(-sb * vx + cb * vz, -1.0f, 1.0f);

    delta_rad = asinf(vpz);
    yaw_joint_rad = atan2f(vpy, vpx);
    cur_yaw_rad = s_gimbal_yaw->state.pos_rad - s_s2_yaw.zero_rad;
    while ((yaw_joint_rad - cur_yaw_rad) > S2_PI)
    {
        yaw_joint_rad -= S2_TWO_PI;
    }
    while ((yaw_joint_rad - cur_yaw_rad) < -S2_PI)
    {
        yaw_joint_rad += S2_TWO_PI;
    }

    yaw_joint_deg = yaw_joint_rad * S2_RAD_TO_DEG;
    pitch_joint_deg = (delta_rad + S2_BASE_TILT_RAD) * S2_RAD_TO_DEG;

    if ((fabsf(yaw_joint_deg) > S2_YAW_LIMIT_DEG) ||
        (fabsf(pitch_joint_deg) > S2_PITCH_LIMIT_DEG))
    {
        if (!quiet)
        {
            LOG_W("aim: out of joint limits y=%ld p=%ld mdeg",
                  to_milli(yaw_joint_deg), to_milli(pitch_joint_deg));
        }
        return false;
    }

    if (!quiet)
    {
        LOG_I("aim: w%ld/%ld -> jy=%ld jp=%ld mdeg",
              to_milli(yaw_deg), to_milli(pitch_deg),
              to_milli(yaw_joint_deg), to_milli(pitch_joint_deg));
    }

    if (!s2_yaw_set_target(yaw_joint_deg, quiet))
    {
        return false;
    }
    if (!s2_pitch_set_target(pitch_joint_deg, now_ms, quiet))
    {
        /* 不要只启动YAW：PITCH没出力会让上部机构压在小YAW上，YAW会拖不动/抖 */
        (void)s2_yaw_stop("aim: pitch not ready");
        return false;
    }
    return true;
}

static void cmd_aim(char *arg, uint32_t now_ms)
{
    float yaw_deg;
    float pitch_deg;

    if ((arg == NULL) || (!parse_two_floats(arg, &yaw_deg, &pitch_deg)))
    {
        LOG_W("aim: need <yaw_deg> <pitch_deg>");
        return;
    }
    (void)s2_aim_world(yaw_deg, pitch_deg, now_ms, false);
}

/**
 * @brief 由两轴实际关节角反算世界角（aim 的逆变换，含 12° 基座倾斜）
 * @note  与 aim 同一约定：yaw 左为正，pitch 上为正，gzero 的水平前向为零；
 *        yaw 归一到 [-pi, pi]。世界零位未标定时返回 (0, 0)。
 */
static void s2_world_from_joints(float *yaw_rad, float *pitch_rad)
{
    float theta;
    float phi;
    float d;
    float cd;
    float sd;
    float ct;
    float st;
    float sb = sinf(S2_BASE_TILT_RAD);
    float cb = cosf(S2_BASE_TILT_RAD);
    float vx;
    float vy;
    float vz;

    *yaw_rad = 0.0f;
    *pitch_rad = 0.0f;
    if ((!s_world_zero_valid) || (s_gimbal_pitch == NULL) || (s_gimbal_yaw == NULL))
    {
        return;
    }
    theta = s_gimbal_yaw->state.pos_rad - s_s2_yaw.zero_rad;
    phi = s_gimbal_pitch->state.pos_rad - s_s2_pitch.zero_rad;
    if ((!isfinite(theta)) || (!isfinite(phi)))
    {
        return;
    }
    d = phi - S2_BASE_TILT_RAD;
    cd = cosf(d);
    sd = sinf(d);
    ct = cosf(theta);
    st = sinf(theta);
    vx = cb * cd * ct - sb * sd;
    vy = cd * st;
    vz = sb * cd * ct + cb * sd;
    *yaw_rad = atan2f(vy, vx);
    *pitch_rad = asinf(s2_clamp(vz, -1.0f, 1.0f));
}

/** 27AutoAim_ws 13B 反馈：链路激活后 100Hz，无论云台是否 active 都发 */
static void vision_feedback_tick(uint32_t now_ms)
{
    uint8_t frame[VISION_FB_FRAME_LEN];
    uint16_t n;
    float yaw_rad = 0.0f;
    float pitch_rad = 0.0f;

    if (!s_vision_link_active)
    {
        return;
    }
    if (s_vision_fb_started &&
        ((uint32_t)(now_ms - s_vision_fb_last_ms) < S2_VISION_FB_PERIOD_MS))
    {
        return;
    }
    s_vision_fb_started = true;
    s_vision_fb_last_ms = now_ms;
    s2_world_from_joints(&yaw_rad, &pitch_rad);
    n = vision_fb_encode(yaw_rad, pitch_rad, frame, (uint16_t)sizeof(frame));
    if (n == VISION_FB_FRAME_LEN)
    {
        (void)uart_debug_write(frame, n, 0U);
    }
}

/** 收到一条完整 17B 下发帧（已通过帧头/长度定界，是否合法由解码器判断） */
static void vision_on_frame(const uint8_t *frame, uint32_t now_ms)
{
    vision_cmd_t cmd;
    float yaw_deg;
    float pitch_deg;

    if (!vision_cmd_decode(frame, VISION_CMD_FRAME_LEN, &cmd))
    {
        s_vision_cmd_bad++;
        return;
    }
    s_vision_cmd_ok++;
    if (!s_vision_link_active)
    {
        s_vision_link_active = true;
        s_vision_fb_started = false;
        s_vision_warned = false;
        LOG_I("vision: link up, 13B fb 100Hz; VOFA CSV off (vision off to restore)");
    }
    if (!cmd.target_valid)
    {
        s_vision_holds++;   /* flag=0 或 depth=0：保持上次目标，绝不把当前角当新目标 */
        return;
    }
    if (s_sine_active)
    {
        s_sine_active = false;
        LOG_I("vision: sine cancelled");
    }
    yaw_deg = cmd.yaw_rad * S2_RAD_TO_DEG;
    pitch_deg = cmd.pitch_rad * S2_RAD_TO_DEG;
    if (s2_aim_world(yaw_deg, pitch_deg, now_ms, true))
    {
        s_vision_targets++;
    }
    else if ((!s_vision_warned) ||
             ((uint32_t)(now_ms - s_vision_warn_ms) >= 1000U))
    {
        s_vision_warned = true;
        s_vision_warn_ms = now_ms;
        LOG_W("vision: target ignored (axis not ready / limit / no gzero)");
    }
}

static void cmd_gstat(void)
{
    if (s_gimbal_pitch != NULL)
    {
        float rel = s_s2_pitch.zero_valid
                  ? ((s_gimbal_pitch->state.pos_rad - s_s2_pitch.zero_rad) * S2_RAD_TO_DEG)
                  : 0.0f;

        LOG_I("gim p: %s pos=%ldmdeg vel=%ldmdeg/s tq=%ldmNm T=%ldC on=%u",
              s_s2_pitch.active ? (s_s2_pitch.recovering ? "RECOVER" : "RUN") : "IDLE",
              to_milli(rel),
              to_milli(s_gimbal_pitch->state.vel_rad_s * S2_RAD_TO_DEG),
              to_milli(s_gimbal_pitch->state.torque_nm),
              (long)(s_gimbal_pitch->state.temp_c + 0.5f),
              (unsigned)s_gimbal_pitch->state.online);
    }
    if (s_gimbal_yaw != NULL)
    {
        float rel = s_s2_yaw.zero_valid
                  ? ((s_gimbal_yaw->state.pos_rad - s_s2_yaw.zero_rad) * S2_RAD_TO_DEG)
                  : 0.0f;

        LOG_I("gim y: %s pos=%ldmdeg vel=%ldmdeg/s cur=%ldmA T=%ldC on=%u",
              s_s2_yaw.active ? "RUN" : "IDLE",
              to_milli(rel),
              to_milli(s_gimbal_yaw->state.vel_rad_s * S2_RAD_TO_DEG),
              to_milli(s_gimbal_yaw->state.current_a),
              (long)(s_gimbal_yaw->state.temp_c + 0.5f),
              (unsigned)s_gimbal_yaw->state.online);
    }
    LOG_I("gim zero: %s base_tilt=%ld mdeg",
          s_world_zero_valid ? "YES" : "NO", to_milli(S2_BASE_TILT_DEG));
    LOG_I("gim vision: %s ok=%lu bad=%lu tgt=%lu hold=%lu",
          s_vision_link_active ? "LINK" : "OFF",
          (unsigned long)s_vision_cmd_ok, (unsigned long)s_vision_cmd_bad,
          (unsigned long)s_vision_targets, (unsigned long)s_vision_holds);
}

/**
 * @brief S2 单轴云台周期拍：2 ms 一次（PITCH 500 Hz set_angle / 小 YAW 500 Hz 0x1FE）
 * @note  放在 1 kHz control_step 之后、同一主循环里；不动 S3 的 0x200 帧。
 */
static void gimbal_tick(uint32_t now_ms)
{
    if (s_gimbal_have_last &&
        ((uint32_t)(now_ms - s_gimbal_last_ms) < S2_TICK_MS))
    {
        return;
    }
    s_gimbal_have_last = true;
    s_gimbal_last_ms = now_ms;
    g_gimbal_ticks++;

    /* 正弦跟踪测试：500Hz控制拍自己生成目标，外部VOFA只负责录波 */
    if (s_sine_active)
    {
        bool axis_active = (s_sine_axis == 0U) ? s_s2_pitch.active : s_s2_yaw.active;
        uint32_t elapsed_ms = now_ms - s_sine_start_ms;

        if (!axis_active)
        {
            s_sine_active = false;
            LOG_W("sine: stopped (%c axis inactive)", (s_sine_axis == 0U) ? 'p' : 'y');
        }
        else if (elapsed_ms >= s_sine_dur_ms)
        {
            if (s_sine_axis == 0U)
            {
                s_s2_pitch.target_deg = s_sine_center_deg;
            }
            else
            {
                s_s2_yaw.target_deg = s_sine_center_deg;
            }
            s_sine_active = false;
            LOG_I("sine: done (%c axis -> center %ldmdeg)",
                  (s_sine_axis == 0U) ? 'p' : 'y', to_milli(s_sine_center_deg));
        }
        else
        {
            float phase = S2_TWO_PI * s_sine_freq_hz * ((float)elapsed_ms / 1000.0f);
            float value = s_sine_center_deg + s_sine_amp_deg * sinf(phase);

            if (s_sine_axis == 0U)
            {
                s_s2_pitch.target_deg = value;
            }
            else
            {
                s_s2_yaw.target_deg = value;
            }
        }
    }

    /* ------------------------------ PITCH ------------------------------ */
    if (s_s2_pitch.active)
    {
        const char *problem = s2_axis_problem(s_gimbal_pitch);

        if (problem != NULL)
        {
            (void)s2_pitch_stop(problem);
        }
        else if (s_s2_pitch.recovering)
        {
            if ((int32_t)(now_ms - s_s2_pitch.recover_at_ms) >= 0)
            {
                s_s2_pitch.recovering = false;
                s_s2_pitch.ramp_deg =
                    (s_gimbal_pitch->state.pos_rad - s_s2_pitch.zero_rad) * S2_RAD_TO_DEG;
                s_s2_pitch.follow_err_ms = 0U;
                LOG_I("pitch: recovered, ramp from %ldmdeg",
                      to_milli(s_s2_pitch.ramp_deg));
            }
        }
        else
        {
            float actual_deg =
                (s_gimbal_pitch->state.pos_rad - s_s2_pitch.zero_rad) * S2_RAD_TO_DEG;
            float err_deg;

            s_s2_pitch.ramp_deg = ramp_limit(s_s2_pitch.ramp_deg,
                                             s_s2_pitch.target_deg,
                                             S2_PITCH_RAMP_DEG_PER_TICK,
                                             S2_PITCH_RAMP_DEG_PER_TICK);
            err_deg = fabsf(s_s2_pitch.ramp_deg - actual_deg);

            if ((!motor_set(s_gimbal_pitch,
                            s_s2_pitch.zero_rad +
                            s_s2_pitch.ramp_deg * S2_DEG_TO_RAD)) ||
                (motor_drrobot_flush() == 0U))
            {
                (void)s2_pitch_stop("apply");
            }
            else if (err_deg > S2_FOLLOW_ERR_DEG)
            {
                s_s2_pitch.follow_err_ms += S2_TICK_MS;
                if (s_s2_pitch.follow_err_ms >= S2_FOLLOW_ERR_MS)
                {
                    (void)s2_pitch_stop("follow err");
                }
            }
            else
            {
                s_s2_pitch.follow_err_ms = 0U;
            }
        }
    }

    /* ------------------------------ 小 YAW ------------------------------ */
    if (s_s2_yaw.live)
    {
        if (s_s2_yaw.active)
        {
            const char *problem = s2_axis_problem(s_gimbal_yaw);

            if (problem != NULL)
            {
                (void)s2_yaw_stop(problem);
            }
            else
            {
                float actual_deg =
                    (s_gimbal_yaw->state.pos_rad - s_s2_yaw.zero_rad) * S2_RAD_TO_DEG;
                float perr_rad;
                float vset;
                float cur;
                float err_deg;
                float yaw_rel_rad;
                bool  pid_bad;
                bool  ramping;

                s_s2_yaw.ramp_deg = ramp_limit(s_s2_yaw.ramp_deg,
                                               s_s2_yaw.target_deg,
                                               S2_YAW_RAMP_DEG_PER_TICK,
                                               S2_YAW_RAMP_DEG_PER_TICK);
                ramping = (fabsf(s_s2_yaw.ramp_deg - s_s2_yaw.target_deg) > 0.01f);
                perr_rad = (s_s2_yaw.zero_rad +
                            s_s2_yaw.ramp_deg * S2_DEG_TO_RAD) -
                           s_gimbal_yaw->state.pos_rad;
                if (fabsf(perr_rad) < S2_YAW_POS_DEADBAND_RAD)
                {
                    perr_rad = 0.0f;
                }
                /* 不用 GM6020 的 1rpm=6deg/s 量化转速做速度环反馈（低速会被放大成46Hz极限环）；
                 * 用13位编码器位置的历史窗口差分估速，48ms窗口、约0.9deg/s分辨率。 */
                if (!s_s2_yaw.vel_hist_ready)
                {
                    for (uint32_t i = 0U; i < S2_YAW_VEL_HIST_N; ++i)
                    {
                        s_s2_yaw.vel_hist[i] = s_gimbal_yaw->state.pos_rad;
                    }
                    s_s2_yaw.vel_hist_idx = 0U;
                    s_s2_yaw.vel_est_rad_s = 0.0f;
                    s_s2_yaw.vel_hist_ready = true;
                }
                else
                {
                    uint32_t hi = s_s2_yaw.vel_hist_idx;
                    float prev = s_s2_yaw.vel_hist[hi];
                    s_s2_yaw.vel_hist[hi] = s_gimbal_yaw->state.pos_rad;
                    s_s2_yaw.vel_hist_idx = (hi + 1U) % S2_YAW_VEL_HIST_N;
                    s_s2_yaw.vel_est_rad_s =
                        (s_gimbal_yaw->state.pos_rad - prev) /
                        (((float)S2_YAW_VEL_HIST_N - 1.0f) * ((float)S2_TICK_MS / 1000.0f));
                }
                vset = s2_clamp(S2_YAW_POS_KP * perr_rad,
                                -S2_YAW_VEL_MAX_RAD_S, S2_YAW_VEL_MAX_RAD_S);
                cur = pid_update(&s_s2_yaw.vel_pid, vset, s_s2_yaw.vel_est_rad_s);
                yaw_rel_rad = actual_deg * S2_DEG_TO_RAD;
                /* 倾斜 yaw 轴带来的重力力矩前馈：负角度时重力往负方向拉，需正电流顶住 */
                cur += -S2_YAW_GRAV_A * sinf(yaw_rel_rad);
                if (ramping)
                {
                    /* 用前馈承担斜坡摩擦，降低积分累积/低速速度量化噪声引起的极限环 */
                    cur += (s_s2_yaw.target_deg > s_s2_yaw.ramp_deg)
                         ? S2_YAW_FF_A : -S2_YAW_FF_A;
                }
                cur = s2_clamp(cur, -S2_YAW_CUR_MAX_A, S2_YAW_CUR_MAX_A);
                err_deg = fabsf(s_s2_yaw.ramp_deg - actual_deg);
                pid_bad = pid_fault(&s_s2_yaw.vel_pid);

                if (pid_bad || (!motor_set(s_gimbal_yaw, cur)))
                {
                    (void)s2_yaw_stop(pid_bad ? "pid fault" : "apply");
                }
                else if (ramping && (err_deg > S2_YAW_RAMP_ERR_DEG))
                {
                    s_s2_yaw.follow_err_ms += S2_TICK_MS;
                    if (s_s2_yaw.follow_err_ms >= S2_YAW_RAMP_ERR_MS)
                    {
                        (void)s2_yaw_stop("follow err");
                    }
                }
                else
                {
                    s_s2_yaw.follow_err_ms = 0U;
                }
            }
        }

        if (!s_s2_yaw.active)
        {
            (void)motor_set(s_gimbal_yaw, 0.0f);
            s_gimbal_yaw->cmd = 0.0f;
        }

        {
            const motor_t *sel[1];

            sel[0] = s_gimbal_yaw;
            (void)motor_dji_flush_selected(sel, 1U);
        }
    }
}

/**
 * @brief 云台 100 Hz VOFA FireWater CSV（shoot 非 ARMED 且云台 active 时自动发）
 * @note  列：ms,pst,ptgt,pramp,ppos,pvel,ptq,pT,perr,
 *             yst,ytgt,yramp,ypos,yvel,ycur,yT,yerr,ycmd,yint,gt,yvest
 *        p/y 角度 mdeg、速度 mdeg/s、力矩 mNm、电流 mA、温度 ℃。
 *        pst: 0=IDLE,1=RECOVER,2=RUN；yst: 0=IDLE,2=RUN。
 *        与 S3 的 21 列 ARMED 遥测互斥，避免两种列数混在 VOFA 里。
 */
static void app_gimbal_telemetry_tick(uint32_t now_ms)
{
    float p_rel_deg;
    float p_err_deg;
    float y_rel_deg;
    float y_err_deg;
    int   p_state;
    int   y_state;
    int   n;

    if (g_safety_state == SAFETY_ARMED)
    {
        s_gim_tlm_started = false;
        return;
    }
    if ((s_gimbal_pitch == NULL) || (s_gimbal_yaw == NULL) ||
        ((!s_s2_pitch.active) && (!s_s2_yaw.active)))
    {
        s_gim_tlm_started = false;
        return;
    }
    if (s_gim_tlm_started &&
        ((uint32_t)(now_ms - s_gim_tlm_last_ms) < S2_TLM_PERIOD_MS))
    {
        return;
    }
    s_gim_tlm_started = true;
    s_gim_tlm_last_ms = now_ms;

    p_state = s_s2_pitch.active ? (s_s2_pitch.recovering ? 1 : 2) : 0;
    y_state = s_s2_yaw.active ? 2 : 0;
    p_rel_deg = s_s2_pitch.zero_valid
              ? ((s_gimbal_pitch->state.pos_rad - s_s2_pitch.zero_rad) * S2_RAD_TO_DEG)
              : 0.0f;
    p_err_deg = s_s2_pitch.ramp_deg - p_rel_deg;
    y_rel_deg = s_s2_yaw.zero_valid
              ? ((s_gimbal_yaw->state.pos_rad - s_s2_yaw.zero_rad) * S2_RAD_TO_DEG)
              : 0.0f;
    y_err_deg = s_s2_yaw.ramp_deg - y_rel_deg;

    n = snprintf(s_gim_tlm_buf, sizeof(s_gim_tlm_buf),
                 "%lu,%d,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%d,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%lu,%ld\n",
                 (unsigned long)now_ms, p_state,
                 to_milli(s_s2_pitch.target_deg),
                 to_milli(s_s2_pitch.ramp_deg),
                 to_milli(p_rel_deg),
                 to_milli(s_gimbal_pitch->state.vel_rad_s * S2_RAD_TO_DEG),
                 to_milli(s_gimbal_pitch->state.torque_nm),
                 (long)(s_gimbal_pitch->state.temp_c + 0.5f),
                 to_milli(p_err_deg),
                 y_state,
                 to_milli(s_s2_yaw.target_deg),
                 to_milli(s_s2_yaw.ramp_deg),
                 to_milli(y_rel_deg),
                 to_milli(s_gimbal_yaw->state.vel_rad_s * S2_RAD_TO_DEG),
                 to_milli(s_gimbal_yaw->state.current_a),
                 (long)(s_gimbal_yaw->state.temp_c + 0.5f),
                 to_milli(y_err_deg),
                 to_milli(s_gimbal_yaw->cmd),
                 to_milli(s_s2_yaw.vel_pid.integral),
                 (unsigned long)g_gimbal_ticks,
                 to_milli(s_s2_yaw.vel_est_rad_s * S2_RAD_TO_DEG));
    if (n > 0)
    {
        (void)uart_debug_write((const uint8_t *)s_gim_tlm_buf, (uint16_t)n, 0U);
    }
}

/* ------------------------------ 串口命令处理 ------------------------------ */

static void cmd_arm(uint32_t now_ms)
{
    uint32_t r;

    if (g_safety_state == SAFETY_ARMED)
    {
        LOG_I("arm: already armed");
        return;
    }
    if (g_safety_state == SAFETY_TRIPPED)
    {
        LOG_W("arm: tripped (0x%lX), send clear first", (unsigned long)g_trip_reasons);
        return;
    }

    r = shoot_health_reasons();
    if (!ctrl_recent(now_ms))
    {
        r |= TRIP_LATE;
    }
    if (r != 0U)
    {
        LOG_W("arm: refused reasons=0x%lX (3 motors online, temp<%luC)",
              (unsigned long)r, (unsigned long)SHOOT_TEMP_LIMIT_C);
        return;
    }

    shoot_reset(&g_shoot);
    s_feed_stall_ms = 0U;
    g_trip_reasons = 0U;
    g_safety_state = SAFETY_ARMED;
    LOG_I("safety: ARMED, targets 0");
}

static void cmd_disarm(void)
{
    (void)gimbal_stop_all("disarm");

    if (g_safety_state == SAFETY_ARMED)
    {
        g_safety_state = SAFETY_DISARMED;
        shoot_reset(&g_shoot);
        shoot_zero_apply();
        LOG_I("safety: DISARMED");
    }
    else if (g_safety_state == SAFETY_TRIPPED)
    {
        LOG_W("disarm: tripped latched (0x%lX), send clear", (unsigned long)g_trip_reasons);
    }
    else
    {
        LOG_I("disarm: already disarmed");
    }
}

static void cmd_clear(void)
{
    uint32_t r;

    if (g_safety_state != SAFETY_TRIPPED)
    {
        LOG_W("clear: not tripped");
        return;
    }

    r = shoot_health_reasons();
    if (r != 0U)
    {
        LOG_W("clear: still unhealthy 0x%lX", (unsigned long)r);
        return;
    }

    g_trip_reasons = 0U;
    g_safety_state = SAFETY_DISARMED;
    shoot_reset(&g_shoot);
    LOG_I("safety: CLEARED -> DISARMED (send arm to enable)");
}

static void cmd_estop(void)
{
    bool gimbal_stopped = gimbal_stop_all("estop");

    if (g_safety_state == SAFETY_ARMED)
    {
        safety_trip(TRIP_USER);
    }
    else if (gimbal_stopped)
    {
        LOG_I("estop: %s, gimbal stopped", safety_state_str(g_safety_state));
    }
    else
    {
        LOG_I("estop: %s, nothing armed", safety_state_str(g_safety_state));
    }
}

static float motor_vel_or_zero(uint8_t i)
{
    return (s_shoot_motors[i] != NULL) ? s_shoot_motors[i]->state.vel_rad_s : 0.0f;
}

static float motor_temp_or_zero(uint8_t i)
{
    return (s_shoot_motors[i] != NULL) ? s_shoot_motors[i]->state.temp_c : 0.0f;
}

static float motor_cur_or_zero(uint8_t i)
{
    return (s_shoot_motors[i] != NULL) ? s_shoot_motors[i]->state.current_a : 0.0f;
}

static float motor_pos_or_zero(uint8_t i)
{
    return (s_shoot_motors[i] != NULL) ? s_shoot_motors[i]->state.pos_rad : 0.0f;
}

/**
 * @brief 50 Hz 原始 CSV 遥测（VOFA FireWater：逗号分隔、\n 结尾、无日志前缀）
 * @note  顺序：ms,state,fire,feeding,ready,ftgt,framp,vL,vR,oL,oR,cL,cR,tL,tR,
 *        fTgt,fRamp,fVel,fOut,fCur,fPos（速度 mrad/s，电流 mA，温度 ℃，角度 mrad）
 *        非阻塞写入 UART 环形缓冲；满了整条丢弃，不影响控制周期。
 */
static void app_telemetry_tick(uint32_t now_ms)
{
    int n;

    /* 只在 ARMED 时发遥测：go 后自动开始，stop/disarm 后自动停。
     * DISARMED 滑行/空闲数据不再占用串口缓冲，也不会把开火段淹没在 0 里。 */
    if (g_safety_state != SAFETY_ARMED)
    {
        s_tlm_started = false;
        return;
    }

    if (s_tlm_started && ((uint32_t)(now_ms - s_tlm_last_ms) < TLM_PERIOD_MS))
    {
        return;
    }
    s_tlm_started = true;
    s_tlm_last_ms = now_ms;

    n = snprintf(s_tlm_buf, sizeof(s_tlm_buf),
                 "%lu,%lu,%u,%u,%u,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld\n",
                 (unsigned long)now_ms,
                 (unsigned long)g_safety_state,
                 (unsigned)g_shoot.fire_request,
                 (unsigned)g_shoot.feeding,
                 (unsigned)shoot_fric_ready(&g_shoot),
                 to_milli(g_shoot.fric_target_rad_s),
                 to_milli(g_shoot.fric_ramp_rad_s),
                 to_milli(motor_vel_or_zero(0U)),
                 to_milli(motor_vel_or_zero(1U)),
                 to_milli(g_shoot.out_fric_l_a),
                 to_milli(g_shoot.out_fric_r_a),
                 to_milli(motor_cur_or_zero(0U)),
                 to_milli(motor_cur_or_zero(1U)),
                 (long)(motor_temp_or_zero(0U) + 0.5f),
                 (long)(motor_temp_or_zero(1U) + 0.5f),
                 to_milli(g_shoot.feed_target_rad_s),
                 to_milli(g_shoot.feed_ramp_rad_s),
                 to_milli(motor_vel_or_zero(2U)),
                 to_milli(g_shoot.out_feed_a),
                 to_milli(motor_cur_or_zero(2U)),
                 to_milli(motor_pos_or_zero(2U)));

    if (n > 0)
    {
        (void)uart_debug_write((const uint8_t *)s_tlm_buf, (uint16_t)n, 0U);
    }
}

static void cmd_stat(void)
{
    LOG_I("stat: %s reasons=0x%lX ticks=%lu",
          safety_state_str(g_safety_state),
          (unsigned long)g_trip_reasons,
          (unsigned long)g_ctrl_ticks);
    LOG_I("stat: fric tgt=%ld/%ld vel=%ld/%ld out=%ld/%ld mrad/s,mA",
          to_milli(g_shoot.fric_target_rad_s), to_milli(g_shoot.fric_ramp_rad_s),
          to_milli(motor_vel_or_zero(0U)), to_milli(motor_vel_or_zero(1U)),
          to_milli(g_shoot.out_fric_l_a), to_milli(g_shoot.out_fric_r_a));
    LOG_I("stat: temp=%lu/%lu/%lu C fire=%u ready=%u feeding=%u",
          (unsigned long)(motor_temp_or_zero(0U) + 0.5f),
          (unsigned long)(motor_temp_or_zero(1U) + 0.5f),
          (unsigned long)(motor_temp_or_zero(2U) + 0.5f),
          (unsigned)g_shoot.fire_request,
          (unsigned)shoot_fric_ready(&g_shoot),
          (unsigned)g_shoot.feeding);
    LOG_I("stat: feed tgt=%ld vel=%ld out=%ld mrad/s,mA",
          to_milli(g_shoot.feed_target_rad_s),
          to_milli(motor_vel_or_zero(2U)),
          to_milli(g_shoot.out_feed_a));
}

static char *skip_ws(char *p)
{
    while ((*p == ' ') || (*p == '\t'))
    {
        p++;
    }
    return p;
}

static void trim_tail(char *p)
{
    size_t n = strlen(p);

    while ((n > 0U) && ((p[n - 1U] == ' ') || (p[n - 1U] == '\t')))
    {
        p[n - 1U] = '\0';
        n--;
    }
}

static void lower_str(char *p)
{
    for (; *p != '\0'; p++)
    {
        if ((*p >= 'A') && (*p <= 'Z'))
        {
            *p = (char)(*p - 'A' + 'a');
        }
    }
}

/** 解析十进制小数（可带 +/-，不带指数），必须整个 token 都合法 */
static bool parse_float_value(const char *s, float *out)
{
    float v = 0.0f;
    float scale = 0.1f;
    float sign = 1.0f;
    bool  any = false;

    if ((s == NULL) || (out == NULL))
    {
        return false;
    }

    s = skip_ws((char *)s);
    if (*s == '+')
    {
        s++;
    }
    else if (*s == '-')
    {
        sign = -1.0f;
        s++;
    }
    while ((*s >= '0') && (*s <= '9'))
    {
        v = v * 10.0f + (float)(*s - '0');
        any = true;
        s++;
    }
    if (*s == '.')
    {
        s++;
        while ((*s >= '0') && (*s <= '9'))
        {
            v += (float)(*s - '0') * scale;
            scale *= 0.1f;
            any = true;
            s++;
        }
    }
    s = skip_ws((char *)s);

    if ((*s != '\0') || (!any) || (!isfinite(v)))
    {
        return false;
    }

    *out = sign * v;
    return true;
}

static void cmd_set_fric(const char *arg)
{
    float v;

    if (g_safety_state != SAFETY_ARMED)
    {
        LOG_W("f: refused, send arm first");
        return;
    }
    if ((arg == NULL) || (!parse_float_value(arg, &v)) ||
        (!shoot_set_fric_target(&g_shoot, v)))
    {
        LOG_W("f: need 0..%lu mrad/s",
              (unsigned long)(SHOOT_FRIC_VEL_MAX_RAD_S * 1000.0f));
        return;
    }
    LOG_I("f: target %ld mrad/s", to_milli(v));
}

static void cmd_set_feed(const char *arg)
{
    float v;

    if (g_safety_state != SAFETY_ARMED)
    {
        LOG_W("t: refused, send arm first");
        return;
    }
    if ((arg == NULL) || (!parse_float_value(arg, &v)) ||
        (!shoot_set_feed_target(&g_shoot, v)))
    {
        LOG_W("t: need 0..%lu mrad/s",
              (unsigned long)(SHOOT_FEED_VEL_MAX_RAD_S * 1000.0f));
        return;
    }
    LOG_I("t: target %ld mrad/s", to_milli(v));
}

static void cmd_set_fire(const char *arg)
{
    if (arg == NULL)
    {
        LOG_W("fire: on|off");
        return;
    }

    if ((strcmp(arg, "on") == 0) || (strcmp(arg, "1") == 0))
    {
        if (g_safety_state != SAFETY_ARMED)
        {
            LOG_W("fire: refused, send arm first");
            return;
        }
        shoot_set_fire(&g_shoot, true);
        LOG_I("fire: ON (feeds when both wheels ready)");
    }
    else if ((strcmp(arg, "off") == 0) || (strcmp(arg, "0") == 0))
    {
        shoot_set_fire(&g_shoot, false);
        LOG_I("fire: OFF");
    }
    else
    {
        LOG_W("fire: on|off");
    }
}

/** 拨弹开环电流调试/反转：feedc <A>（可负；0 停止）；只在 ARMED 时有效，不驱动摩擦轮 */
static void cmd_feedc(const char *arg)
{
    float v;

    if (g_safety_state != SAFETY_ARMED)
    {
        LOG_W("feedc: arm first");
        return;
    }
    if ((arg == NULL) || (!parse_float_value(arg, &v)) ||
        (fabsf(v) > SHOOT_FEED_CURRENT_MAX_A) ||
        (!shoot_set_manual_current(&g_shoot, v)))
    {
        LOG_W("feedc: need -%lu..%lu mA",
              (unsigned long)(SHOOT_FEED_CURRENT_MAX_A * 1000.0f),
              (unsigned long)(SHOOT_FEED_CURRENT_MAX_A * 1000.0f));
        return;
    }
    if (v > 0.0f)
    {
        LOG_I("feedc: %ld mA forward (feedc 0 to stop)", to_milli(v));
    }
    else if (v < 0.0f)
    {
        LOG_I("feedc: %ld mA REVERSE (feedc 0 to stop)", to_milli(v));
    }
    else
    {
        LOG_I("feedc: OFF");
    }
}

/** unjam：清错/arm 后反转 SHOOT_FEED_UNJAM_A 持续 SHOOT_FEED_UNJAM_MS（到点自动停） */
static void cmd_unjam(uint32_t now_ms)
{
    if (g_safety_state == SAFETY_TRIPPED)
    {
        cmd_clear();
    }
    if (g_safety_state == SAFETY_DISARMED)
    {
        cmd_arm(now_ms);
    }
    if (g_safety_state != SAFETY_ARMED)
    {
        LOG_W("unjam: not armed");
        return;
    }
    if (!shoot_set_manual_current(&g_shoot, -SHOOT_FEED_UNJAM_A))
    {
        LOG_W("unjam: failed");
        return;
    }
    s_unjam_active = true;
    s_unjam_until_ms = now_ms + SHOOT_FEED_UNJAM_MS;
    LOG_I("unjam: reverse %ld mA for %lu ms",
          to_milli(SHOOT_FEED_UNJAM_A), (unsigned long)SHOOT_FEED_UNJAM_MS);
}

/** 解析无符号十进制整数，*end 指向第一个非数字字符（可为 '\0'） */
static bool parse_u32(const char *s, uint32_t *out, const char **end)
{
    uint32_t v = 0U;
    bool any = false;

    if ((s == NULL) || (out == NULL))
    {
        return false;
    }
    while ((*s >= '0') && (*s <= '9'))
    {
        if (v > 1000000U)
        {
            return false;
        }
        v = v * 10U + (uint32_t)(*s - '0');
        any = true;
        s++;
    }
    if (!any)
    {
        return false;
    }
    *out = v;
    if (end != NULL)
    {
        *end = s;
    }
    return true;
}

/** arm（若未使能），复用同样的健康检查；TRIPPED 拒绝 */
static bool ensure_armed(uint32_t now_ms)
{
    if (g_safety_state == SAFETY_ARMED)
    {
        return true;
    }
    if (g_safety_state == SAFETY_TRIPPED)
    {
        LOG_W("shot: tripped (0x%lX), send clear first", (unsigned long)g_trip_reasons);
        return false;
    }
    cmd_arm(now_ms);
    return (g_safety_state == SAFETY_ARMED);
}

/** 未设置有效目标时用默认摩擦轮速度 / t1 */
static void prepare_shot_targets(void)
{
    if (g_shoot.fric_target_rad_s < SHOOT_FRIC_READY_MIN_RAD_S)
    {
        (void)shoot_set_fric_target(&g_shoot, GO_DEFAULT_FRIC_RAD_S);
    }
    if (g_shoot.feed_target_rad_s <= 0.0f)
    {
        (void)shoot_set_feed_target(&g_shoot, GO_DEFAULT_FEED_RAD_S);
    }
}

/** 单发：每次拨盘输出轴前进 45°（8 槽），第一颗之前可自动 arm/等摩擦轮就绪 */
static void cmd_shot(uint32_t now_ms)
{
    if (g_shoot.burst_active)
    {
        LOG_W("shot: busy (%u left)", (unsigned)g_shoot.burst_left);
        return;
    }
    if (!ensure_armed(now_ms))
    {
        return;
    }
    prepare_shot_targets();
    if (!shoot_schedule_burst(&g_shoot, 1U, 0U))
    {
        LOG_W("shot: schedule failed");
        return;
    }
    LOG_I("shot: 1 round queued (fric=%ld feed=%ld mrad/s)",
          to_milli(g_shoot.fric_target_rad_s),
          to_milli(g_shoot.feed_target_rad_s));
}

/** 连发：burst N [间隔ms]；每颗 45°，相邻两颗开始拨送的间隔默认 500 ms */
static void cmd_burst(const char *arg, uint32_t now_ms)
{
    uint32_t count = 0U;
    uint32_t gap = SHOOT_BURST_DEFAULT_INTERVAL_MS;
    const char *rest = NULL;
    const char *tail = NULL;

    if ((arg == NULL) || (!parse_u32(arg, &count, &rest)))
    {
        LOG_W("burst: N [ms]");
        return;
    }
    rest = skip_ws((char *)rest);
    if (*rest != '\0')
    {
        if ((!parse_u32(rest, &gap, &tail)) || (*skip_ws((char *)tail) != '\0'))
        {
            LOG_W("burst: N [ms]");
            return;
        }
    }
    if ((count == 0U) || (count > SHOOT_BURST_MAX) ||
        (gap > SHOOT_BURST_MAX_INTERVAL_MS))
    {
        LOG_W("burst: need 1..%u rounds, gap 0..%lu ms",
              (unsigned)SHOOT_BURST_MAX, (unsigned long)SHOOT_BURST_MAX_INTERVAL_MS);
        return;
    }
    if (g_shoot.burst_active)
    {
        LOG_W("burst: busy (%u left)", (unsigned)g_shoot.burst_left);
        return;
    }
    if (!ensure_armed(now_ms))
    {
        return;
    }
    prepare_shot_targets();
    if (!shoot_schedule_burst(&g_shoot, (uint16_t)count, gap))
    {
        LOG_W("burst: schedule failed");
        return;
    }
    LOG_I("burst: %lu rounds, gap %lu ms queued (45 deg/shot)",
          (unsigned long)count, (unsigned long)gap);
}

/**
 * @brief 一键发射：arm（若未使能）→ 目标为 0 时用默认摩擦轮目标/t1 → fire on
 * @note  同样经过 arm 的健康检查和拨弹互锁；TRIPPED 时必须先 clear。
 *        已有非零目标时保留（例如先 f 25 再 go）；stop/disarm 仍是一键停。
 */
static void cmd_go(uint32_t now_ms)
{
    if (g_safety_state == SAFETY_TRIPPED)
    {
        LOG_W("go: tripped (0x%lX), send clear first", (unsigned long)g_trip_reasons);
        return;
    }
    if (g_safety_state == SAFETY_DISARMED)
    {
        cmd_arm(now_ms);
        if (g_safety_state != SAFETY_ARMED)
        {
            return;
        }
    }

    prepare_shot_targets();

    shoot_set_fire(&g_shoot, true);
    LOG_I("go: fric=%ld feed=%ld mrad/s, fire ON (feeds when wheels ready)",
          to_milli(g_shoot.fric_target_rad_s),
          to_milli(g_shoot.feed_target_rad_s));
}

/* --------------------- 大然属性读写的串口桥（无 USB-CAN 时） ---------------------
 * 只在 PITCH 未运行时允许。地址是十进制属性键码，例如：
 *   32102 angle_gain, 32103 speed_gain, 32104 speed_integrator_gain,
 *   32107 inertia, 32108 input_filter_bandwidth。
 * drr 的应答在 app_run 尾部由 app_dr_debug_tick 打印；值按 m(×0.001) 打印。
 */
static void cmd_dr_read(const char *arg, uint32_t now_ms)
{
    float    af;
    uint16_t addr;

    if ((arg == NULL) || (!parse_float_value(arg, &af)) || (!isfinite(af)) ||
        (af < 0.0f) || (af > 65535.0f))
    {
        LOG_W("drr: <addr>");
        return;
    }
    if (s_s2_pitch.active)
    {
        LOG_W("dr: pitch active; send gstop first");
        return;
    }
    if (s_dr_wait_active)
    {
        LOG_W("dr: busy (wait for previous result)");
        return;
    }
    if ((int32_t)(now_ms - s_dr_save_until_ms) < 0)
    {
        LOG_W("dr: save in progress; wait");
        return;
    }
    addr = (uint16_t)(af + 0.5f);
    s_dr_wait_active = true;
    s_dr_wait_addr = addr;
    s_dr_wait_ms = now_ms;
    LOG_I("drr: queued addr=%u", (unsigned)addr);
}

static void cmd_dr_write(char *arg, uint32_t now_ms)
{
    float    af;
    float    vf;
    uint16_t addr;

    if ((arg == NULL) || (!parse_two_floats(arg, &af, &vf)) ||
        (!isfinite(af)) || (!isfinite(vf)) || (af < 0.0f) || (af > 65535.0f))
    {
        LOG_W("drw: <addr> <float>");
        return;
    }
    if (s_s2_pitch.active)
    {
        LOG_W("dr: pitch active; send gstop first");
        return;
    }
    if (s_dr_wait_active)
    {
        LOG_W("dr: busy (wait for previous result)");
        return;
    }
    if ((int32_t)(now_ms - s_dr_save_until_ms) < 0)
    {
        LOG_W("dr: save in progress; wait");
        return;
    }
    addr = (uint16_t)(af + 0.5f);
    if (!motor_drrobot_write_property_f32(s_gimbal_pitch, addr, vf, now_ms))
    {
        LOG_W("drw: send failed (bus/pending)");
        return;
    }
    /* 写完自动排队读回一次，几毫秒后应打印 dr: addr = value */
    s_dr_wait_active = true;
    s_dr_wait_addr = addr;
    s_dr_wait_ms = now_ms;
    LOG_I("drw: sent addr=%u val=%ldm; reading back...",
          (unsigned)addr, (long)(vf * 1000.0f), (unsigned)addr);
}

static void cmd_dr_save(uint32_t now_ms)
{
    if (s_s2_pitch.active)
    {
        LOG_W("dr: pitch active; send gstop first");
        return;
    }
    if (s_dr_wait_active)
    {
        LOG_W("dr: busy (wait for previous result)");
        return;
    }
    if ((int32_t)(now_ms - s_dr_save_until_ms) < 0)
    {
        LOG_W("dr: already saving; wait");
        return;
    }
    if (!motor_drrobot_save_config(s_gimbal_pitch))
    {
        LOG_W("drsave: send failed");
        return;
    }
    s_dr_save_until_ms = now_ms + 2000U;
    LOG_I("drsave: sent; wait ~2s then power cycle the motor");
}

/** 正弦跟踪测试：sine p|y <amp_deg> <freq_hz> <cycles>，围绕当前 target 摆动 */
static void cmd_sine(char *arg, uint32_t now_ms)
{
    char   axis;
    char  *rest;
    float  amp;
    float  freq;
    float  cycles;
    bool   is_pitch;
    float  duration_s;

    if ((arg == NULL) || (*arg == '\0'))
    {
        LOG_W("sine: p|y <amp> <freq_hz> <cycles>  (or: sine stop)");
        return;
    }
    if (strncmp(arg, "stop", 4) == 0)
    {
        if (s_sine_active)
        {
            s_sine_active = false;
            if (s_sine_axis == 0U)
            {
                s_s2_pitch.target_deg = s_sine_center_deg;
            }
            else
            {
                s_s2_yaw.target_deg = s_sine_center_deg;
            }
            LOG_I("sine: stopped -> center %ldmdeg", to_milli(s_sine_center_deg));
        }
        else
        {
            LOG_I("sine: idle");
        }
        return;
    }
    if (s_sine_active)
    {
        LOG_W("sine: already running; send 'sine stop' first");
        return;
    }

    axis = arg[0];
    rest = arg + 1;
    if ((axis != 'p') && (axis != 'y'))
    {
        LOG_W("sine: axis must be p or y");
        return;
    }
    is_pitch = (axis == 'p');
    if ((is_pitch && ((!s_s2_pitch.active) || s_s2_pitch.recovering)) ||
        ((!is_pitch) && (!s_s2_yaw.active)))
    {
        LOG_W("sine: %c axis not RUN; p 0 / y 0 and wait", axis);
        return;
    }
    if (!parse_three_floats(rest, &amp, &freq, &cycles))
    {
        LOG_W("sine: p|y <amp> <freq_hz> <cycles>");
        return;
    }
    if ((!isfinite(amp)) || (!isfinite(freq)) || (!isfinite(cycles)) ||
        (amp <= 0.0f) || (amp > 5.0f) || (freq < 0.2f) || (freq > 20.0f) ||
        (cycles < 1.0f) || (cycles > 200.0f))
    {
        LOG_W("sine: amp 0..5deg, freq 0.2..20Hz, cycles 1..200");
        return;
    }
    duration_s = cycles / freq;
    if (duration_s > 120.0f)
    {
        LOG_W("sine: duration too long (>120s)");
        return;
    }
    s_sine_axis = is_pitch ? 0U : 1U;
    s_sine_amp_deg = amp;
    s_sine_freq_hz = freq;
    s_sine_center_deg = is_pitch ? s_s2_pitch.target_deg : s_s2_yaw.target_deg;
    s_sine_start_ms = now_ms;
    s_sine_dur_ms = (uint32_t)(duration_s * 1000.0f + 0.5f);
    s_sine_active = true;
    LOG_I("sine: %c amp=%ldmdeg freq=%ldmHz cycles=%ld center=%ldmdeg dur=%lums",
          axis, to_milli(amp), (long)(freq * 1000.0f), (long)cycles,
          to_milli(s_sine_center_deg), (unsigned long)s_sine_dur_ms);
}

static void app_cmd_exec(char *line, uint32_t now_ms)
{
    char *p;
    char *cmd;
    char *arg = NULL;

    p = skip_ws(line);
    trim_tail(p);
    if (*p == '\0')
    {
        return;
    }

    cmd = p;
    while ((*p != '\0') && (*p != ' ') && (*p != '\t'))
    {
        p++;
    }
    if (*p != '\0')
    {
        *p = '\0';
        arg = skip_ws(p + 1);
        trim_tail(arg);
        lower_str(arg);
    }
    lower_str(cmd);

    /* 任何手动运动/急停/标定命令都取消正在跑的正弦测试（否则下一拍会被覆盖） */
    if (s_sine_active &&
        ((strcmp(cmd, "p") == 0) || (strcmp(cmd, "pitch") == 0) ||
         (strcmp(cmd, "y") == 0) || (strcmp(cmd, "yaw") == 0) ||
         (strcmp(cmd, "aim") == 0) || (strcmp(cmd, "gstop") == 0) ||
         (strcmp(cmd, "gzero") == 0) || (strcmp(cmd, "gz") == 0)))
    {
        s_sine_active = false;
        LOG_I("sine: cancelled by '%s'", cmd);
    }

    if ((strcmp(cmd, "help") == 0) || (strcmp(cmd, "?") == 0))
    {
        LOG_I("cmd: go|stop|shot|burst N [ms]|unjam|arm|disarm|clear|estop|feedc A|f/t <rad/s>|fire on|off|stat");
        LOG_I("tlm: ms,state,fire,feeding,ready,ftgt,framp,vL,vR,oL,oR,cL,cR,tL,tR,fTgt,fRamp,fVel,fOut,fCur,fPos");
        LOG_I("gim: p/y <deg> joint | aim <yaw> <pitch> world | gzero | gstat | gstop");
        LOG_I("gim: yaw limit +-3600, pitch limit +-90, ramp 8deg/s, base tilt 12deg");
        LOG_I("gim: gzero saves zero to flash; boot restores (aim 0 0 -> saved pose)");
        LOG_I("gtlm: ms,pst,ptgt,pramp,ppos,pvel,ptq,pT,perr,yst,ytgt,yramp,ypos,yvel,ycur,yT,yerr,ycmd,yint,gt,yvest");
        LOG_I("dr: drr <addr> | drw <addr> <float> | drsave (gstop first; addr 32102..32108)");
        LOG_I("sine: sine p|y <ampdeg> <freqHz> <cycles> | sine stop (around current target)");
        LOG_I("vision: 17B rx auto links, 13B fb 100Hz, VOFA CSV paused | vision off | vision");
    }
    else if ((strcmp(cmd, "stat") == 0) || (strcmp(cmd, "s") == 0))
    {
        cmd_stat();
    }
    else if ((strcmp(cmd, "go") == 0) || (strcmp(cmd, "shoot") == 0))
    {
        cmd_go(now_ms);
    }
    else if (strcmp(cmd, "shot") == 0)
    {
        cmd_shot(now_ms);
    }
    else if (strcmp(cmd, "burst") == 0)
    {
        cmd_burst(arg, now_ms);
    }
    else if (strcmp(cmd, "arm") == 0)
    {
        cmd_arm(now_ms);
    }
    else if ((strcmp(cmd, "disarm") == 0) || (strcmp(cmd, "stop") == 0))
    {
        cmd_disarm();
    }
    else if (strcmp(cmd, "clear") == 0)
    {
        cmd_clear();
    }
    else if (strcmp(cmd, "estop") == 0)
    {
        cmd_estop();
    }
    else if ((strcmp(cmd, "f") == 0) || (strcmp(cmd, "fric") == 0))
    {
        cmd_set_fric(arg);
    }
    else if ((strcmp(cmd, "t") == 0) || (strcmp(cmd, "feed") == 0))
    {
        cmd_set_feed(arg);
    }
    else if (strcmp(cmd, "fire") == 0)
    {
        cmd_set_fire(arg);
    }
    else if (strcmp(cmd, "feedc") == 0)
    {
        cmd_feedc(arg);
    }
    else if (strcmp(cmd, "unjam") == 0)
    {
        cmd_unjam(now_ms);
    }
    else if ((strcmp(cmd, "p") == 0) || (strcmp(cmd, "pitch") == 0))
    {
        cmd_pitch(arg, now_ms);
    }
    else if ((strcmp(cmd, "y") == 0) || (strcmp(cmd, "yaw") == 0))
    {
        cmd_yaw(arg);
    }
    else if (strcmp(cmd, "aim") == 0)
    {
        cmd_aim(arg, now_ms);
    }
    else if ((strcmp(cmd, "gzero") == 0) || (strcmp(cmd, "gz") == 0))
    {
        cmd_gzero();
    }
    else if ((strcmp(cmd, "gstat") == 0) || (strcmp(cmd, "gs") == 0))
    {
        cmd_gstat();
    }
    else if (strcmp(cmd, "gstop") == 0)
    {
        if (!gimbal_stop_all("gstop"))
        {
            LOG_I("gstop: gimbal already idle");
        }
    }
    else if (strcmp(cmd, "drr") == 0)
    {
        cmd_dr_read(arg, now_ms);
    }
    else if (strcmp(cmd, "drw") == 0)
    {
        cmd_dr_write(arg, now_ms);
    }
    else if (strcmp(cmd, "drsave") == 0)
    {
        cmd_dr_save(now_ms);
    }
    else if (strcmp(cmd, "sine") == 0)
    {
        cmd_sine(arg, now_ms);
    }
    else if (strcmp(cmd, "vision") == 0)
    {
        if ((arg != NULL) && (strcmp(arg, "off") == 0))
        {
            if (s_vision_link_active)
            {
                s_vision_link_active = false;
                s_vision_fb_started = false;
                s_vision_rx_have = 0U;
                LOG_I("vision: link off; VOFA CSV back");
            }
            else
            {
                LOG_I("vision: already off");
            }
        }
        else
        {
            LOG_I("vision: %s ok=%lu bad=%lu tgt=%lu hold=%lu",
                  s_vision_link_active ? "LINK" : "OFF",
                  (unsigned long)s_vision_cmd_ok, (unsigned long)s_vision_cmd_bad,
                  (unsigned long)s_vision_targets, (unsigned long)s_vision_holds);
        }
    }
    else
    {
        LOG_W("cmd: unknown '%s' (try help)", cmd);
    }
}

/** 文本命令的一个字节（保留原来的行缓冲行为） */
static void app_cmd_char(uint8_t ch, uint32_t now_ms)
{
    if ((ch == '\r') || (ch == '\n'))
    {
        if (s_cmd_overflow)
        {
            s_cmd_overflow = false;
            s_cmd_len = 0U;
            LOG_W("cmd: line too long");
            return;
        }
        if (s_cmd_len == 0U)
        {
            return;
        }
        s_cmd_line[s_cmd_len] = '\0';
        s_cmd_len = 0U;
        app_cmd_exec(s_cmd_line, now_ms);
    }
    else if ((ch == '\b') || (ch == 0x7FU))
    {
        if (s_cmd_len > 0U)
        {
            s_cmd_len--;
        }
    }
    else if ((ch == ' ') || (ch == '\t') ||
             ((ch >= 0x21U) && (ch <= 0x7EU)))
    {
        if (s_cmd_len < (CMD_LINE_MAX - 1U))
        {
            s_cmd_line[s_cmd_len] = (char)ch;
            s_cmd_len++;
        }
        else
        {
            s_cmd_overflow = true;
        }
    }
}

/**
 * @brief USART1 字节流分流：识别 27AutoAim 二进制帧，其余仍走文本命令行
 * @note  17B 下发帧交给 vision_on_frame；13B 反馈帧（本机不发反方向）整帧丢弃。
 *        候选帧头之后不足整帧的字节不会再漏进文本解析器。
 */
static void app_rx_byte(uint8_t ch, uint32_t now_ms)
{
    for (;;)
    {
        if (s_vision_rx_have == 0U)
        {
            if (ch == VISION_HEAD)
            {
                s_vision_rx_buf[0] = ch;
                s_vision_rx_have = 1U;
                return;
            }
            app_cmd_char(ch, now_ms);
            return;
        }
        if (s_vision_rx_have == 1U)
        {
            if (ch == VISION_CMD)
            {
                s_vision_rx_buf[1] = ch;
                s_vision_rx_have = 2U;
                return;
            }
            s_vision_rx_have = 0U;
            app_cmd_char(VISION_HEAD, now_ms);
            continue;   /* 当前字节可能是新的 0x42，重新处理 */
        }
        if (s_vision_rx_have == 2U)
        {
            if ((ch == VISION_CMD_LEN_FIELD) || (ch == VISION_FB_LEN_FIELD))
            {
                s_vision_rx_buf[2] = ch;
                s_vision_rx_expect = (ch == VISION_CMD_LEN_FIELD)
                                   ? (uint8_t)VISION_CMD_FRAME_LEN
                                   : (uint8_t)VISION_FB_FRAME_LEN;
                s_vision_rx_have = 3U;
                return;
            }
            s_vision_rx_have = 0U;
            app_cmd_char(VISION_HEAD, now_ms);
            app_cmd_char(VISION_CMD, now_ms);
            continue;   /* 当前字节重新处理 */
        }
        s_vision_rx_buf[s_vision_rx_have] = ch;
        s_vision_rx_have++;
        if (s_vision_rx_have >= s_vision_rx_expect)
        {
            s_vision_rx_have = 0U;
            if (s_vision_rx_expect == VISION_CMD_FRAME_LEN)
            {
                vision_on_frame(s_vision_rx_buf, now_ms);
            }
        }
        return;
    }
}

/** 轮询串口收到的字节（非阻塞） */
static void app_cmd_poll(uint32_t now_ms)
{
    uint8_t ch;

    while (uart_debug_read_byte(&ch))
    {
        app_rx_byte(ch, now_ms);
    }
}

void app_init(void)
{
    board_init();

    /* 打开独立异常，越界/未对齐等问题能给出比 HardFault 更精确的现场 */
    fault_init();
    log_init();
    uart_debug_init();

    app_print_build_info();

    LOG_I("cpu: %lu Hz", (unsigned long)board_cpu_hz());

    motor_mgr_init();

    if (can_drv_init())
    {
        uint16_t motor_count;

        motor_dji_set_tx(can_drv_tx);
        motor_dm_set_tx(can_drv_tx);
        motor_drrobot_set_tx(can_drv_tx);

        /* 7 个电机全部登记（只登记/解析反馈；这里不调用 flush，不会出力） */
        motor_count = motor_config_init_all();
        LOG_I("can: started");
        LOG_I("motors: %u/%u", (unsigned)motor_count, (unsigned)MOTOR_CFG_COUNT);
        if (motor_count == 0U)
        {
            LOG_E("motors: none registered (config error)");
        }
    }
    else
    {
        LOG_E("can: init failed");
    }

    /* S3 三个电机的控制对象；即使登记失败也会得到 NULL/未 attach 的指针，arm 会被拒绝 */
    s_shoot_motors[0] = motor_config_motor(MOTOR_CFG_FRIC_L);
    s_shoot_motors[1] = motor_config_motor(MOTOR_CFG_FRIC_R);
    s_shoot_motors[2] = motor_config_motor(MOTOR_CFG_FEED);
    shoot_init(&g_shoot, s_shoot_motors[0], s_shoot_motors[1], s_shoot_motors[2]);

    /* S2 单轴云台测试：只绑定 PITCH 与小 YAW，不动大 YAW / 折叠 */
    s_gimbal_pitch = motor_config_motor(MOTOR_CFG_PITCH);
    s_gimbal_yaw   = motor_config_motor(MOTOR_CFG_SMALL_YAW);
    (void)memset(&s_s2_pitch, 0, sizeof(s_s2_pitch));
    (void)memset(&s_s2_yaw, 0, sizeof(s_s2_yaw));
    s_gimbal_last_ms   = 0U;
    s_gimbal_have_last = false;
    s_world_zero_valid = false;
    s_restore_pending = false;
    s_saved_pitch_zero_rad = 0.0f;
    s_saved_yaw_zero_raw = 0U;
    {
        float    saved_pitch_zero = 0.0f;
        uint16_t saved_yaw_raw = 0U;

        if (s2_cal_load(&saved_pitch_zero, &saved_yaw_raw))
        {
            s_saved_pitch_zero_rad = saved_pitch_zero;
            s_saved_yaw_zero_raw = (uint32_t)saved_yaw_raw;
            s_restore_pending = true;
            LOG_I("gzero: flash zero found, waiting feedback");
        }
    }
    {
        pid_cfg_t yaw_cfg;

        yaw_cfg.kp            = S2_YAW_VEL_KP;
        yaw_cfg.ki            = S2_YAW_VEL_KI;
        yaw_cfg.kd            = 0.0f;
        yaw_cfg.out_min       = -S2_YAW_CUR_MAX_A;
        yaw_cfg.out_max       =  S2_YAW_CUR_MAX_A;
        yaw_cfg.integral_limit = S2_YAW_INTEGRAL_MAX_A;
        yaw_cfg.deadband      = S2_YAW_VEL_DEADBAND_RAD_S;
        yaw_cfg.dt            = ((float)S2_TICK_MS / 1000.0f);
        if (!pid_init(&s_s2_yaw.vel_pid, &yaw_cfg))
        {
            LOG_E("gimbal: yaw velocity PID init failed");
        }
    }
    g_ctrl_ticks   = 0U;
    g_gimbal_ticks = 0U;
    g_safety_state = SAFETY_DISARMED;
    g_trip_reasons = 0U;
    s_ctrl_last_ms = 0U;
    s_ctrl_have_last = false;
    s_cmd_len = 0U;
    s_cmd_overflow = false;
    s_tlm_last_ms = 0U;
    s_tlm_started = false;
    s_gim_tlm_last_ms = 0U;
    s_gim_tlm_started = false;
    LOG_I("safety: S3 DISARMED (zero output); type help on UART");
    LOG_I("gimbal: S2 ready (p/y, aim, gzero, gstat, gstop)");

#if (APP_CAN_DEBUG == 1)
    app_can_dbg_init();
#endif

#if (APP_FAULT_SELFTEST == 1)
    app_fault_selftest();
#endif
}

static void app_dr_debug_tick(uint32_t now_ms)
{
    uint16_t addr = 0U;
    float    value = 0.0f;

    if (!s_dr_wait_active)
    {
        return;
    }
    if ((s_gimbal_pitch != NULL) &&
        motor_drrobot_take_property(s_gimbal_pitch, &addr, &value))
    {
        if (isfinite(value))
        {
            LOG_I("dr: %u = %ldm (x0.001)", (unsigned)addr,
                  (long)(value * 1000.0f));
        }
        else
        {
            LOG_W("dr: %u = nan/inf", (unsigned)addr);
        }
        s_dr_wait_active = false;
        return;
    }
    if ((uint32_t)(now_ms - s_dr_wait_ms) > 500U)
    {
        if (s_gimbal_pitch != NULL)
        {
            motor_drrobot_cancel_property(s_gimbal_pitch);
        }
        LOG_W("dr: read %u timeout", (unsigned)s_dr_wait_addr);
        s_dr_wait_active = false;
        return;
    }
    /* 读请求若撞上正常轮询的 pending，不报错，下一拍自动再发；同一时刻最多一个请求。 */
    if (s_gimbal_pitch != NULL)
    {
        (void)motor_drrobot_request_property(s_gimbal_pitch, s_dr_wait_addr, now_ms);
    }
}

void app_run(void)
{
    uint32_t       now_ms = HAL_GetTick();
    can_rx_frame_t frame;

    while (can_drv_receive(&frame))
    {
        (void)motor_mgr_dispatch(frame.bus, frame.id, frame.data, frame.len, now_ms);
#if (APP_CAN_DEBUG == 1)
        app_can_dbg_on_frame(&frame);
#endif
    }

    motor_mgr_tick(now_ms);

    /* 若 Flash 有保存的世界零位：首帧反馈到后即在串口命令前恢复 */
    s2_restore_zero_task();

    app_cmd_poll(now_ms);

    if (s_unjam_active && ((int32_t)(now_ms - s_unjam_until_ms) >= 0))
    {
        s_unjam_active = false;
        (void)shoot_set_manual_current(&g_shoot, 0.0f);
        LOG_I("unjam: done");
    }

#if (APP_CAN_DEBUG == 1)
    app_can_dbg_tick(now_ms);
#endif

    /* 大然参数轮询：内部会按 2 ms 间隔限速；没有登记电机时为空操作 */
    if ((int32_t)(now_ms - s_dr_save_until_ms) >= 0)
    {
        motor_drrobot_poll(now_ms);
    }
    app_dr_debug_tick(now_ms);

    /* 1 kHz 控制拍：非阻塞，没到新的一毫秒就立刻返回 */
    if (!s_ctrl_have_last)
    {
        s_ctrl_have_last = true;
        s_ctrl_last_ms = now_ms;
        control_step(false);
    }
    else if (now_ms != s_ctrl_last_ms)
    {
        uint32_t gap = now_ms - s_ctrl_last_ms;

        s_ctrl_last_ms = now_ms;
        control_step(gap > CTRL_MAX_GAP_MS);
    }

    /* S2 单轴云台测试：2 ms 一拍，独立于 S3 安全状态机 */
    gimbal_tick(now_ms);

    if (s_vision_link_active)
    {
        /* 视觉二进制链路：TX 只发 13B 反馈，停发文本遥测（115200 带不动两套） */
        vision_feedback_tick(now_ms);
    }
    else
    {
        app_telemetry_tick(now_ms);
        app_gimbal_telemetry_tick(now_ms);
    }

    uart_debug_poll();
}
