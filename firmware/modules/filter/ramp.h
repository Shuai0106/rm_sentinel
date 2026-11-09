/**
  ******************************************************************************
  * @file    ramp.h
  * @brief   斜率限制（目标整形）
  *
  * 职责
  *   把阶跃目标变成斜坡目标，限制每个周期最多变化多少。
  *
  * 对外接口
  *   ramp_limit()  无状态版本：给定当前值、目标、上下限步长，返回新值
  *   ramp_t        有状态版本，方便按模块保存
  *
  * 依赖
  *   仅 stdint/stdbool。
  *
  * 为什么第一级就要限速
  *   云台「目标偏移大就抽搐」的常见根因不是 PID 不行，而是阶跃目标直接进环。
  *   先把目标限速，再谈增益，通常比换算法有效。
  ******************************************************************************
  */
#ifndef MODULES_FILTER_RAMP_H
#define MODULES_FILTER_RAMP_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 有状态的斜坡
 */
typedef struct
{
    float value;    /**< 当前输出 */
    bool  primed;   /**< 首次调用用目标直接初始化，避免从 0 爬上来 */
} ramp_t;

/**
 * @brief 无状态斜率限制
 * @param current  当前值
 * @param target   目标值
 * @param up_step  每周期最大上升量（正数）
 * @param down_step 每周期最大下降量（正数）
 * @return 限制后的值
 */
float ramp_limit(float current, float target, float up_step, float down_step);

/**
 * @brief 复位斜坡（下次调用会直接跳到目标）
 */
void ramp_reset(ramp_t *r);

/**
 * @brief 有状态更新
 */
float ramp_update(ramp_t *r, float target, float up_step, float down_step);

#ifdef __cplusplus
}
#endif

#endif /* MODULES_FILTER_RAMP_H */
