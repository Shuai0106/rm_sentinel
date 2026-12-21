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
  *   shoot_set_fire()        fire 请求（是否允许拨弹）；真正拨弹还要摩擦轮就绪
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
  *     拨弹 ±2.5 A（配置表上限 ±10 A）。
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

/** 摩擦轮（输出轴转速） */
#define SHOOT_FRIC_VEL_MAX_RAD_S        30.0f   /**< 目标上限（约 5500 转子 rpm） */
#define SHOOT_FRIC_CURRENT_MAX_A        4.0f    /**< 每路电流限幅（初始保守值） */
#define SHOOT_FRIC_ACCEL_RAD_S2         10.0f   /**< 目标斜坡：0→30 约 3 s */
#define SHOOT_FRIC_KP                   0.20f   /**< A / (rad/s) */
#define SHOOT_FRIC_KI                   1.5f    /**< A / (rad/s·s) */
#define SHOOT_FRIC_DEADBAND_RAD_S       0.05f
#define SHOOT_FRIC_READY_MIN_RAD_S      5.0f    /**< 低于此速度永不判就绪 */
#define SHOOT_FRIC_READY_ENGAGE_RATIO   0.80f   /**< 未拨弹→允许拨弹的门槛 */
#define SHOOT_FRIC_READY_HOLD_RATIO     0.70f   /**< 拨弹中→继续保持的门槛 */

/** 拨弹盘（输出轴转速） */
#define SHOOT_FEED_VEL_MAX_RAD_S        3.0f    /**< 目标上限（约 1030 转子 rpm） */
#define SHOOT_FEED_CURRENT_MAX_A        2.5f    /**< 电流限幅（配置表上限 10 A） */
#define SHOOT_FEED_ACCEL_RAD_S2         0.5f    /**< 目标斜坡：0→1 约 2 s */
#define SHOOT_FEED_KP                   0.80f   /**< A / (rad/s) */
#define SHOOT_FEED_KI                   3.0f    /**< A / (rad/s·s) */
#define SHOOT_FEED_DEADBAND_RAD_S       0.01f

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
 * @brief 设置 fire 请求（关掉时拨弹输出在下一个 update 变为 0）
 */
void shoot_set_fire(shoot_t *s, bool on);

/**
 * @brief 两摩擦轮是否达到“就绪”门槛（带拨弹回差）
 * @note  只看目标转速和反馈速度；不含 fire_request。
 */
bool shoot_fric_ready(const shoot_t *s);

/**
 * @brief 每 1 ms 调用一次
 * @return true 正常；false 表示输入非法 / 电机未绑定 / PID 故障（三路输出已清零）
 */
bool shoot_update(shoot_t *s);

#ifdef __cplusplus
}
#endif

#endif /* MODULES_SHOOT_SHOOT_H */
