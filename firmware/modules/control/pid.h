/**
  ******************************************************************************
  * @file    pid.h
  * @brief   位置式 PID（带死区、积分限幅、抗饱和、NaN 检测）
  *
  * 职责
  *   单输入单输出的位置式控制器。只算输出，不碰硬件。
  *
  * 对外接口
  *   pid_init()    绑定参数
  *   pid_update()  每个控制周期调用一次
  *   pid_reset()   清积分与历史
  *   pid_fault()   是否出过 NaN/Inf
  *
  * 依赖
  *   仅 math.h。无 HAL、无 RTOS。
  *
  * 四个必须有的细节（都是踩坑换来的）
  *   1. **微分作用于测量值**而不是误差：d = -kd*(meas - prev_meas)/dt
  *      这样目标阶跃时不会产生微分冲击（setpoint kick）。
  *   2. **死区**：误差小于 deadband 时按 0 处理，治静差抖动。
  *   3. **抗饱和**：输出已饱和且误差还在往同方向推时，停止积分；
  *      同时积分项本身限幅，防止长时间饱和后积分吹爆。
  *   4. **NaN/Inf 检测**：一旦算出非有限值，立即置 fault 并输出 0。
  *      **故障是锁存的** —— 之后所有 pid_update() 都返回 0，
  *      必须显式 pid_reset() 才恢复。理由：算出 NaN 说明上游数据已坏，
  *      自动恢复会让「偶发 NaN」变成查不到的抖动。
  *      没有这一条，云台会出现「突然乱甩」且极难定位。
  *
  * 已知限制
  *   假设调用周期固定（cfg.dt 不变）。周期变化的场景请每次重算或改用增量式。
  ******************************************************************************
  */
#ifndef MODULES_CONTROL_PID_H
#define MODULES_CONTROL_PID_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief PID 参数
 */
typedef struct
{
    float kp;
    float ki;
    float kd;
    float out_min;      /**< 输出下限（含符号） */
    float out_max;      /**< 输出上限 */
    float integral_limit;/**< 积分项绝对值上限（0 表示不限） */
    float deadband;     /**< 误差死区（绝对值） */
    float dt;           /**< 控制周期，秒 */
} pid_cfg_t;

/**
 * @brief PID 实例
 */
typedef struct
{
    pid_cfg_t cfg;
    float     integral;
    float     prev_measure;
    float     out;
    bool      primed;       /**< 是否已有上一次测量值 */
    bool      fault;        /**< 是否发生过 NaN/Inf */
    uint32_t  fault_count;
} pid_t;

/**
 * @brief 初始化。参数非法时退化为全零输出。
 */
bool pid_init(pid_t *pid, const pid_cfg_t *cfg);

/**
 * @brief 清状态（积分、历史、故障位）
 */
void pid_reset(pid_t *pid);

/**
 * @brief 计算一次
 * @return 限幅后的输出；参数非法或出过故障时返回 0
 */
float pid_update(pid_t *pid, float setpoint, float measure);

/**
 * @brief 是否出过故障
 */
bool pid_fault(const pid_t *pid);

#ifdef __cplusplus
}
#endif

#endif /* MODULES_CONTROL_PID_H */
