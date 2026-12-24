/**
  ******************************************************************************
  * @file    shoot.h
  * @brief   S3 发射链：M3508 ×2 摩擦轮速度 PI + M2006 拨弹速度 PI
  *
  * 职责
  *   只做纯计算：根据目标速度和反馈速度，用电流环外环 PI 算出三路电流指令。
  *   不碰 HAL，不直接调用 motor_set / flush；是否出力、是否允许拨弹由 app 的
  *   安全闸门决定。因此可在 PC 上单独测试。
  *
  * 对外接口
  *   shoot_init()            绑定三个电机（可为 NULL，此时 update 返回 false）
  *   shoot_reset()           清目标/斜坡/PID/输出（arm、disarm、trip 后调用）
  *   shoot_set_fric_target() 摩擦轮目标转速（输出轴 rad/s，0~30）
  *   shoot_set_feed_target() 拨弹目标转速（输出轴 rad/s，0~3）
  *   shoot_set_fire()        fire 请求（连续拨弹）；真正拨弹还要摩擦轮就绪
  *   shoot_schedule_burst()  单发/连发 N 发（按拨盘位置步进，间隔 ms）
  *   shoot_fric_ready()      两摩擦轮是否达到目标转速的约定比例
  *   shoot_update()          每个 1 ms 控制周期调用一次，刷新三路输出
  *
  * 单位约定（沿用 motor.h）
  *   state.vel_rad_s 是**输出轴** rad/s（驱动已除减速比并应用 dir）。
  *   两个摩擦轮经过 dir 处理后，正电流都朝“弹丸向外”，因此目标都为正。
  *
  * 安全相关（与 app 的安全闸门配合）
  *   - 目标速度都是斜坡上升，不给阶跃。
  *   - 输出电流限幅：摩擦轮 ±4 A/路（配置表上限 ±20 A）；
  *     拨弹 ±4 A（配置表上限 ±10 A；起始静摩擦余量，靠堵转保护兜底）。
  *   - 拨弹互锁：fire_request 且两摩擦轮都 >= max(5 rad/s, 80% 目标) 才开始拨弹；
  *     已在拨弹时低于 max(5 rad/s, 70% 目标) 就停（带回差，避免边界抖动）。
  *   - fire_request 撤销、摩擦轮未就绪、目标改 0：拨弹输出立即为 0（自由滑行）。
  *   - 反馈速度非有限值 / PID 故障：update 返回 false，三路输出清零。
  *
  * 以下增益/限值是保守的**初始值**，上板后按实测响应调整（都在本文件宏里）。
  ******************************************************************************
  */
#ifndef MODULES_SHOOT_SHOOT_H
#define MODULES_SHOOT_SHOOT_H

#include <stdint.h>
#include <stdbool.h>

#include "motor.h"
#include "pid.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ------------------------------ 可调参数 --------------------------------- */

/** 控制周期：1 kHz */
#define SHOOT_DT_S                      0.001f

/** 摩擦轮（真实轮子角速度 rad/s：M3508 无减速箱，轮子=转子 1:1；D≈60mm） */
#define SHOOT_FRIC_VEL_MAX_RAD_S        950.0f  /**< 目标上限（约 9070 rpm；24m/s 理论需 ~890 rad/s） */
#define SHOOT_FRIC_CURRENT_MAX_A        4.0f    /**< 每路电流限幅（初始保守值） */
#define SHOOT_FRIC_ACCEL_RAD_S2         192.0f  /**< 目标斜坡：折算后的物理值（原 10×19.203） */
#define SHOOT_FRIC_KP                   0.0104f /**< A / (rad/s)：原 0.20÷19.203 */
#define SHOOT_FRIC_KI                   0.078f  /**< A / (rad/s·s)：原 1.5÷19.203 */
#define SHOOT_FRIC_DEADBAND_RAD_S       0.96f
#define SHOOT_FRIC_READY_MIN_RAD_S      96.0f   /**< 低于此速度永不判就绪（原 5×19.203） */
#define SHOOT_FRIC_READY_ENGAGE_RATIO   0.80f   /**< 未拨弹→允许拨弹的门槛 */
#define SHOOT_FRIC_READY_HOLD_RATIO     0.70f   /**< 拨弹中→继续保持的门槛 */

/** 拨弹盘（输出轴转速） */
#define SHOOT_FEED_VEL_MAX_RAD_S        25.0f   /**< 8槽：25rad/s≈31.8发/s（25Hz需19.63，30Hz需23.56） */
#define SHOOT_FEED_CURRENT_MAX_A        10.0f   /**< 高速连续拨弹用到 C610 上限 10 A（t15 时 6A 多次饱和） */
#define SHOOT_FEED_ACCEL_RAD_S2         20.0f   /**< 目标斜坡：0→24 约 1.2 s（原 0.5 太慢） */
#define SHOOT_FEED_KP                   0.50f   /**< A / (rad/s) */
#define SHOOT_FEED_KI                   0.8f    /**< A / (rad/s·s)（原 3.0 振荡，调小） */
#define SHOOT_FEED_DEADBAND_RAD_S       0.01f

/** 单发 / 连发：按 M2006 输出轴位置步进（8 槽拨弹盘：360/8 = 45°） */
#define SHOOT_FEED_STEP_RAD             (6.28318530718f / 8.0f)
#define SHOOT_FEED_STEP_TOL_RAD         0.02f   /**< 到位容差（约 1.1°） */
#define SHOOT_FEED_STEP_DONE_VEL_RAD_S  0.05f   /**< 到位时还要求速度足够小，避免滑过头 */
/** 位置步进直接给电流（不再用速度 PI）：前馈驱动 + 按制动距离切换反向刹车 */
#define SHOOT_FEED_STEP_DRIVE_A         6.0f    /**< 前进驱动电流（A）；5A 仍卡，最后试 6A；再不行改机械 */
#define SHOOT_FEED_STEP_BRAKE_A         2.0f    /**< 反向制动电流（A） */
#define SHOOT_FEED_STEP_DECEL_RAD_S2    2.0f    /**< 制动距离估计用的减速度（保守值） */
#define SHOOT_FEED_UNJAM_A              3.0f    /**< unjam 反转退弹电流（A，负向） */
#define SHOOT_FEED_UNJAM_MS             300U    /**< unjam 反转持续时间（ms），到点自动停 */
#define SHOOT_FEED_JAM_BACK_RAD         SHOOT_FEED_STEP_RAD /**< 卡弹自动反转整槽=45°（半槽 22.5° 不够） */
#define SHOOT_FEED_JAM_RETRIES          2U      /**< 单发每颗 / 连续模式连续卡顿最多自动反转 2 次 */
#define SHOOT_FEED_JAM_RESET_MS         1000U   /**< 连续模式恢复后正常运行 1s，重试预算清零 */
#define SHOOT_BURST_DEFAULT_INTERVAL_MS 500U    /**< burst 不给间隔时用 */
#define SHOOT_BURST_MAX                 100U    /**< 一次最多 N 发 */
#define SHOOT_BURST_MAX_INTERVAL_MS     60000U

/** 堵转保护（app 的 1 kHz 控制拍用）：feeding 且电流 >= 一半限幅 + 速度≈0 持续 MS */
#define SHOOT_FEED_STALL_CURRENT_A      (SHOOT_FEED_CURRENT_MAX_A * 0.5f)
#define SHOOT_FEED_STALL_VEL_RAD_S      0.05f
#define SHOOT_FEED_STALL_MS             400U

/* ------------------------------ 数据结构 -------------------------------- */

/**
 * @brief 发射链控制器实例（含诊断量，只读）
 */
typedef struct
{
    motor_t *fric_l;
    motor_t *fric_r;
    motor_t *feed;

    /* 指令与状态 */
    float   fric_target_rad_s;  /**< 用户请求的摩擦轮目标（输出轴） */
    float   feed_target_rad_s;  /**< 用户请求的拨弹目标（输出轴） */
    float   fric_ramp_rad_s;    /**< 斜坡后的摩擦轮目标 */
    float   feed_ramp_rad_s;    /**< 斜坡后的拨弹目标 */
    bool    fire_request;       /**< 用户 fire 请求 */
    bool    feeding;            /**< 当前是否满足互锁、正在拨弹 */
    /* 单发 / 连发（位置步进）状态 */
    bool     burst_active;       /**< 单发/连发序列进行中 */
    uint16_t burst_left;         /**< 尚未开始拨送的颗数 */
    uint32_t burst_interval_ms;  /**< 相邻两颗开始拨送的间隔 */
    uint32_t last_step_start_ms; /**< 上一颗开始时刻 */
    bool     burst_has_started;  /**< 本次序列是否已开始过第一颗 */
    bool     step_active;        /**< 当前一颗正在走到目标位置 */
    float    step_target_rad;    /**< 当前颗的目标绝对位置（输出轴） */
    bool     jam_reverse_active; /**< 正在自动反转退卡 */
    float    step_forward_target_rad; /**< 当前颗的原始前进目标 */
    uint8_t  jam_retries_left;   /**< 本颗剩余自动重试次数 */
    bool     cont_recover_active;     /**< 连续拨弹卡住后正在反转半/整槽 */
    float    cont_recover_target_rad; /**< 连续拨弹反转的目标位置 */
    uint8_t  cont_jam_retries_left;   /**< 本次连续发射剩余自动重试次数 */
    uint32_t cont_recovered_at_ms;    /**< 最近一次连续恢复完成时刻，用于重置重试预算 */
    /* 拨弹开环电流调试（feedc，仅 ARMED 时） */
    bool     manual_current_active;
    float    manual_current_a;

    /* 本周期算出的电流指令（A），由 app 在安全闸门通过后下发 */
    float   out_fric_l_a;
    float   out_fric_r_a;
    float   out_feed_a;

    pid_t   pid_l;
    pid_t   pid_r;
    pid_t   pid_feed;
} shoot_t;

/* ------------------------------ 对外接口 -------------------------------- */

/**
 * @brief 初始化并绑定三个电机（允许 NULL；update 会返回 false）
 */
void shoot_init(shoot_t *s, motor_t *fric_l, motor_t *fric_r, motor_t *feed);

/**
 * @brief 复位：目标=0、fire=0、斜坡=0、PID 清积分/故障、三路输出=0
 * @note  保留电机指针。arm/disarm/trip 时都要调用，避免带着上一次的目标重新上电。
 */
void shoot_reset(shoot_t *s);

/**
 * @brief 设置摩擦轮目标转速（输出轴 rad/s）
 * @return false 表示参数非法/超范围（保持原目标不变）
 */
bool shoot_set_fric_target(shoot_t *s, float rad_s);

/**
 * @brief 设置拨弹目标转速（输出轴 rad/s）；只存目标，fire 后才会运行
 * @return false 表示参数非法/超范围
 */
bool shoot_set_feed_target(shoot_t *s, float rad_s);

/**
 * @brief 设置连续拨弹 fire 请求（关掉时取消单发/连发序列并在下一拍停拨）
 */
void shoot_set_fire(shoot_t *s, bool on);

/**
 * @brief 安排单发/连发：每个 shot 让拨盘前进 SHOOT_FEED_STEP_RAD（45°）
 * @param count       发数（1~SHOOT_BURST_MAX）
 * @param interval_ms 相邻两颗开始拨送的间隔（0~SHOOT_BURST_MAX_INTERVAL_MS）
 * @return false 参数非法
 * @note  切换 fire_request=true；摩擦轮未就绪会等待；发完自动 fire_request=false。
 */
bool shoot_schedule_burst(shoot_t *s, uint16_t count, uint32_t interval_ms);

/**
 * @brief 拨弹开环电流（调试/反转排卡用，0 关闭）
 * @param amps -SHOOT_FEED_CURRENT_MAX_A ~ +SHOOT_FEED_CURRENT_MAX_A（正=送弹，负=反转）
 * @note 会取消连续/单发/连发，不改摩擦轮目标；0 关闭。
 */
bool shoot_set_manual_current(shoot_t *s, float amps);

/**
 * @brief 卡住时请求自动反转（单发/连发步进，或连续速度模式）
 * @return true 已进入反转重试；false 不可重试（手动模式/正在反转/次数用完）→ 调用方应 TRIP_STALL
 */
bool shoot_try_jam_recover(shoot_t *s);

/**
 * @brief 两摩擦轮是否达到“就绪”门槛（带拨弹回差）
 * @note  只看目标转速和反馈速度；不含 fire_request。
 */
bool shoot_fric_ready(const shoot_t *s);

/**
 * @brief 每 1 ms 调用一次
 * @param now_ms 当前毫秒时刻（单发/连发间隔用；允许 32 位回绕）
 * @return true 正常；false 表示输入非法 / 电机未绑定 / PID 故障（三路输出已清零）
 */
bool shoot_update(shoot_t *s, uint32_t now_ms);

#ifdef __cplusplus
}
#endif

#endif /* MODULES_SHOOT_SHOOT_H */
