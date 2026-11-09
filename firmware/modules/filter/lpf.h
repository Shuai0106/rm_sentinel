/**
  ******************************************************************************
  * @file    lpf.h
  * @brief   一阶低通滤波器
  *
  * 职责
  *   抑制测量噪声与高频抖动。
  *
  * 对外接口
  *   lpf_init()    按截止频率与采样频率算系数
  *   lpf_update()  每次采样调用一次
  *   lpf_reset()   清状态
  *
  * 依赖
  *   仅 stdint/stdbool/math。
  *
  * 参数怎么定
  *   截止频率越低越平滑、相位滞后越大。速度环反馈常用 50~200 Hz，
  *   具体要以实测抖动和相位裕度为依据，不要凭感觉填。
  *
  * 已知限制
  *   固定采样周期假设；调用频率变化时系数必须重新算。
  ******************************************************************************
  */
#ifndef MODULES_FILTER_LPF_H
#define MODULES_FILTER_LPF_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 一阶低通
 */
typedef struct
{
    float alpha;    /**< 滤波系数，0~1，越大越平滑 */
    float value;    /**< 当前输出 */
    bool  primed;   /**< 首次直接取输入，避免从 0 收敛 */
} lpf_t;

/**
 * @brief 初始化
 * @param f          滤波器
 * @param cutoff_hz  截止频率
 * @param sample_hz  调用频率
 * @return false 表示参数非法（此时滤波退化为直通）
 */
bool lpf_init(lpf_t *f, float cutoff_hz, float sample_hz);

/**
 * @brief 复位（下次调用直接用输入值）
 */
void lpf_reset(lpf_t *f);

/**
 * @brief 更新一次
 */
float lpf_update(lpf_t *f, float x);

#ifdef __cplusplus
}
#endif

#endif /* MODULES_FILTER_LPF_H */
