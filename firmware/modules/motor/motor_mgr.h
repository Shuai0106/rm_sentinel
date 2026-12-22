/**
  ******************************************************************************
  * @file    motor_mgr.h
  * @brief   电机注册表与反馈分发
  *
  * 职责
  *   1. 登记所有电机（电机对象由各驱动/配置代码静态定义）
  *   2. 收到一帧 CAN 反馈时，按 (总线, 反馈 ID) 找到对应电机并调用其解析函数
  *   3. 周期做全链路超时检测，并汇总掉线数量
  *
  * 对外接口
  *   motor_mgr_init()      清空注册表
  *   motor_mgr_register()  登记一个电机
  *   motor_mgr_dispatch()  CAN 收到帧时调用
  *   motor_mgr_tick()      周期调用
  *   motor_mgr_offline_count() 掉线电机数
  *
  * 依赖
  *   motor.h。无 HAL、无 RTOS、无全局可变状态以外的副作用。
  *
  * 为什么要有这一层
  *   CAN 接收回调只知道「哪个总线、哪个 ID」。
  *   需要一张表把它翻译成「哪个电机」，否则每个驱动的解析函数
  *   都要在中断里写一串 if-else。
  ******************************************************************************
  */
#ifndef MODULES_MOTOR_MOTOR_MGR_H
#define MODULES_MOTOR_MOTOR_MGR_H

#include <stdint.h>
#include <stdbool.h>

#include "motor.h"

#ifdef __cplusplus
extern "C" {
#endif

/** 最多登记多少个电机 */
#define MOTOR_MGR_MAX   12U

/**
 * @brief 清空注册表
 */
void motor_mgr_init(void);

/**
 * @brief 登记一个电机
 * @return false 表示表满、参数非法、或 (总线, 反馈ID) 重复
 * @note  重复登记必须失败：否则同一帧会被两个电机解析，
 *        表现为两边数据都在跳。
 */
bool motor_mgr_register(motor_t *m);

/**
 * @brief 按 (总线, 反馈 ID) 查找
 */
motor_t *motor_mgr_find(uint8_t can_bus, uint16_t fb_id);

/**
 * @brief 把一帧反馈分发给对应电机
 * @return true 表示找到了接收者
 */
bool motor_mgr_dispatch(uint8_t can_bus, uint16_t fb_id,
                        const uint8_t *data, uint8_t len, uint32_t now_ms);

/**
 * @brief 周期调用：刷新全部电机的 online 标志
 */
void motor_mgr_tick(uint32_t now_ms);

/**
 * @brief 已登记的电机的数量
 */
uint16_t motor_mgr_count(void);

/**
 * @brief 按下标取电机（用于遍历/诊断）
 */
motor_t *motor_mgr_at(uint16_t index);

/**
 * @brief 掉线电机数量（primed 且 !online）
 */
uint16_t motor_mgr_offline_count(void);

#ifdef __cplusplus
}
#endif

#endif /* MODULES_MOTOR_MOTOR_MGR_H */
