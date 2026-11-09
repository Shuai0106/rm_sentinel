/**
  ******************************************************************************
  * @file    ballistics.h
  * @brief   弹道解算（重力补偿 + 飞行时间）
  *
  * 职责
  *   在忽略空气阻力的模型下，给定水平距离与高度差，求发射俯仰角与飞行时间。
  *
  * 对外接口
  *   ballistics_solve()  求低伸弹道（直接瞄准优先）
  *
  * 依赖
  *   math.h。无 HAL、无 RTOS。
  *
  * 模型
  *   抛体运动：
  *     x(t) = v·cosθ·t
  *     y(t) = v·sinθ·t − ½·g·t²
  *   消去 t 得
  *     h = d·tanθ − g·d² / (2·v²·cos²θ)
  *   令 u = tanθ，化成关于 u 的二次方程，闭式求解 —— 不需要迭代。
  *
  * 已知限制
  *   1. **不建模空气阻力与弹丸下坠曲线**。真实弹道需要用测速数据标定，
  *      本模块只提供重力补偿的几何解，标定修正由上层叠加。
  *   2. 只返回低伸解（远小于 90° 的那个根），符合实战习惯。
  *   3. 距离超过 v²/g 时无解，返回 false。
  ******************************************************************************
  */
#ifndef MODULES_GIMBAL_BALLISTICS_H
#define MODULES_GIMBAL_BALLISTICS_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 解算参数
 */
typedef struct
{
    float bullet_speed_mps;  /**< 弹丸初速度，m/s（由摩擦轮转速标定得到） */
    float gravity;           /**< 重力加速度，m/s² */
} ballistics_cfg_t;

/**
 * @brief 求解发射俯仰角
 * @param cfg            参数
 * @param distance_m     水平距离，m（必须 > 0）
 * @param height_diff_m  目标相对枪口的高度差，m（向上为正）
 * @param out_pitch_rad  输出俯仰角，弧度，向上为正
 * @param out_flight_time_s 输出飞行时间，秒
 * @return false 表示不可达（超出射程 / 参数非法）
 */
bool ballistics_solve(const ballistics_cfg_t *cfg, float distance_m, float height_diff_m,
                      float *out_pitch_rad, float *out_flight_time_s);

#ifdef __cplusplus
}
#endif

#endif /* MODULES_GIMBAL_BALLISTICS_H */
