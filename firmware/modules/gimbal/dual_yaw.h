/**
  ******************************************************************************
  * @file    dual_yaw.h
  * @brief   串联双 YAW 分配（大 YAW 低频跟随 + 小 YAW 高频精瞄）
  *
  * 职责
  *   把一个「目标朝向角」分配给两个串联的 YAW 关节：
  *     大 YAW 承担低频大行程，小 YAW 承担高频小角度。
  *   在任一关节触限时做**重分配**，而不是简单夹断。
  *
  * 对外接口
  *   dual_yaw_init()              绑定参数
  *   dual_yaw_update()            每周期调用，产出两个关节目标角
  *   dual_yaw_set_big_zero_valid() 大 YAW 零位是否可信
  *
  * 依赖
  *   lpf.h。无 HAL、无 RTOS。
  *
  * 为什么是「频域分工」而不是「平均分担」
  *   两个关节特性完全不同：大 YAW 扭矩大但惯量大、响应慢；
  *   小 YAW 惯量小、带宽高但行程短。平均分担会让大电机追不上快变化、
  *   小电机被大行程拖累，表现为「低速能用、高速抖」。
  *
  * 角度约定
  *   全部用**度**。串联关系为 θ_total = θ_big + θ_small。
  *   θ_target 与 θ_big 应在同一连续角域（不做 ±180° 折叠），
  *   折叠/展开由上层负责。
  *
  * 已知限制
  *   1. 重分配时大 YAW 指令可能阶跃；上位机侧应保证目标本身是连续的。
  *   2. 不做大 YAW 的速率限制（低通已提供平滑），必要时由控制层再加。
  *   3. 零位失效时必须由上层调用 set_big_zero_valid(false)，本模块只负责拒动。
  ******************************************************************************
  */
#ifndef MODULES_GIMBAL_DUAL_YAW_H
#define MODULES_GIMBAL_DUAL_YAW_H

#include <stdint.h>
#include <stdbool.h>

#include "lpf.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 分配参数
 */
typedef struct
{
    float big_min_deg;      /**< 大 YAW 软限位下限（留线束余量） */
    float big_max_deg;      /**< 大 YAW 软限位上限 */
    float small_min_deg;    /**< 小 YAW 软限位下限 */
    float small_max_deg;    /**< 小 YAW 软限位上限 */
    float big_cutoff_hz;    /**< 大 YAW 跟随截止频率，典型 1~2 Hz */
    float dt_s;             /**< 控制周期，秒 */
} dual_yaw_cfg_t;

/**
 * @brief 分配器实例
 */
typedef struct
{
    dual_yaw_cfg_t cfg;
    lpf_t          big_lpf;
    bool           big_zero_valid;   /**< 大 YAW 绝对零位是否可信 */
    bool           primed;
    uint32_t       redistribute_count; /**< 因限位重分配的次数，用于诊断 */
    uint32_t       infeasible_count;   /**< 无解次数 */
} dual_yaw_t;

/**
 * @brief 初始化
 * @return false 表示参数非法
 */
bool dual_yaw_init(dual_yaw_t *y, const dual_yaw_cfg_t *cfg);

/**
 * @brief 复位（下一拍大 YAW 直接对齐目标）
 */
void dual_yaw_reset(dual_yaw_t *y);

/**
 * @brief 设置大 YAW 零位是否可信
 * @note  上电自检失败时必须置 false，本模块会拒绝输出，避免云台打到底。
 */
void dual_yaw_set_big_zero_valid(dual_yaw_t *y, bool valid);

/**
 * @brief 分配一次
 * @param y              分配器
 * @param target_deg     目标总朝向（连续角域）
 * @param big_meas_deg   大 YAW 当前角（预留，当前实现未使用）
 * @param small_meas_deg 小 YAW 当前角（预留，当前实现未使用）
 * @param out_big_deg    大 YAW 指令输出
 * @param out_small_deg  小 YAW 指令输出
 * @return true  = 可达，输出有效
 *         false = 不可达或零位失效，输出被夹到边界（上层应降级/保持）
 */
bool dual_yaw_update(dual_yaw_t *y, float target_deg,
                     float big_meas_deg, float small_meas_deg,
                     float *out_big_deg, float *out_small_deg);

#ifdef __cplusplus
}
#endif

#endif /* MODULES_GIMBAL_DUAL_YAW_H */
