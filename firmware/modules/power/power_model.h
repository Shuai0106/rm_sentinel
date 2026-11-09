/**
  ******************************************************************************
  * @file    power_model.h
  * @brief   底盘功率估计与限幅（不依赖裁判系统下发的实际功率）
  *
  * 职责
  *   1. 由「电机电流 + 转速」估计单个电机的实际功率
  *   2. 给定功率预算时，等比缩各电机电流，反解出满足预算的电流
  *
  * 对外接口
  *   power_model_power()    单电机功率估计
  *   power_model_current()  由目标功率反解电流
  *   power_model_limit()    多电机功率限幅（原地修改电流数组）
  *
  * 依赖
  *   仅 math.h。无 HAL、无 RTOS。
  *
  * 为什么必须自建
  *   2027 协议 `0x0202` 的前 8 字节**全是保留位**（表 1-13），
  *   协议不再下发底盘电压/电流/实际功率。功率环只能靠本地模型。
  *
  * 模型来源
  *   二次型：P = k1·I² + k2·ω² + kt·I·ω + constant
  *   系数取自战队旧车标定（`power_control.c`），换电机/换减速比必须重标。
  *
  * 已知限制
  *   1. 系数是工况相关的经验值，不是物理推导，换硬件必重标。
  *   2. 反解在功率不可达时返回 false，调用方按保守值处理。
  ******************************************************************************
  */
#ifndef MODULES_POWER_POWER_MODEL_H
#define MODULES_POWER_POWER_MODEL_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 功率模型系数
 */
typedef struct
{
    float k1;       /**< 电流平方项 */
    float k2;       /**< 转速平方项 */
    float kt;       /**< 电流×转速交叉项 */
    float constant; /**< 空载基础功率（摩擦、驱动损耗） */
} power_model_t;

/**
 * @brief 旧车标定值（M3508 + 特定减速比），换硬件必须重新标定
 */
extern const power_model_t POWER_MODEL_LEGACY;

/**
 * @brief 单电机功率估计
 * @param m       系数
 * @param current 电机电流（与协议同量纲的原始值）
 * @param rpm     电机转速（rpm）
 * @return 估计功率 W；参数非法返回 0
 */
float power_model_power(const power_model_t *m, float current, float rpm);

/**
 * @brief 由目标功率反解电流
 * @param m            系数
 * @param rpm          转速
 * @param target_power 目标功率 W
 * @param positive     是否取正向解（与原电流方向一致）
 * @param out_current  输出电流
 * @return false 表示该功率在此转速下不可达
 */
bool power_model_current(const power_model_t *m, float rpm, float target_power,
                         bool positive, float *out_current);

/**
 * @brief 多电机功率限幅
 * @param m        系数
 * @param currents 电流数组，原地修改
 * @param rpms     转速数组
 * @param n        电机数
 * @param budget   功率预算 W
 * @return 实际使用的缩放系数（1.0 表示没限）
 * @note  若总功率未超预算则原样返回；超预算则等比缩放后反解电流。
 */
float power_model_limit(const power_model_t *m, float *currents, const float *rpms,
                        uint8_t n, float budget);

#ifdef __cplusplus
}
#endif

#endif /* MODULES_POWER_POWER_MODEL_H */
