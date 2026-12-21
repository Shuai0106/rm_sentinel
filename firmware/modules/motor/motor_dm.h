/**
  ******************************************************************************
  * @file    motor_dm.h
  * @brief   达妙 DM4310 驱动（MIT 模式）
  *
  * 职责
  *   1. 把位置/速度/kp/kd/前馈力矩打包成 MIT 8 字节帧
  *   2. 解析达妙 8 字节反馈帧（位置/速度/力矩/温度/错误码）
  *   3. 使能/失能命令
  *
  * 对外接口
  *   motor_dm_set_tx()   注入 CAN 发送函数
  *   motor_dm_attach()   纳管一个 DM4310（会设置 ops，并把 mode 置为 MIT）
  *   motor_dm_flush()    每周期调用一次，给每个电机发一帧
  *   motor_dm_enable()   使能/失能
  *
  * 依赖
  *   motor.h、can_tx.h。无 HAL、无 RTOS，可在 PC 上测试。
  *
  * MIT 量程（DM-J4310-2EC V1.1，2026-12-21 DMTool Read Param 实测）
  *   P_MAX = 12.5664 rad, V_MAX = 30 rad/s, T_MAX = 10 N·m
  *   KP_MAX = 500, KD_MAX = 5
  *   如果上位机 Read Param 读到的值不同，改下面的宏，不要改算法。
  *
  * 反馈帧（DM-J4310-2EC V1.1 手册）
  *   data[0] = (ERR << 4) | (CAN_ID 低 4 位)
  *   data[1..2] = 位置 16 位; data[3] = 速度[11:4];
  *   data[4] = 速度[3:0]<<4 | 力矩[11:8]; data[5] = 力矩[7:0];
  *   data[6] = MOS 温度; data[7] = 线圈温度
  *   ERR: 0=失能, 1=使能正常, 8=过压, 9=欠压, A=过流,
  *        B=MOS 过温, C=线圈过温, D=通讯丢失, E=过载
  *
  * 重要约定
  *   - 达妙协议的位置/速度/力矩已经是**输出轴**物理量，
  *     所以配置时 motor_t.gear_ratio 应为 1.0，驱动不会再次除减速比。
  *   - MIT 必须先使能（motor_dm_enable(m, true)）再下发力矩。
  *   - mode == MOTOR_MODE_OFF 时仍会发一帧零力矩（pos/vel/kp/kd/torque 全为 0），
  *     而不是不发——不发会让电机保留上一条力矩指令。
  ******************************************************************************
  */
#ifndef MODULES_MOTOR_MOTOR_DM_H
#define MODULES_MOTOR_MOTOR_DM_H

#include <stdint.h>
#include <stdbool.h>

#include "motor.h"
#include "can_tx.h"

#ifdef __cplusplus
extern "C" {
#endif

/** 最多管理多少个达妙电机 */
#define MOTOR_DM_MAX    8U

/* DM-J4310-2EC V1.1 的 MIT 量程。P_MAX 按电机实测 12.5664（不是资料默认 12.5） */
#define DM4310_P_MAX_RAD    12.5664f
#define DM4310_V_MAX_RAD_S  30.0f
#define DM4310_T_MAX_NM     10.0f
#define DM4310_KP_MAX       500.0f
#define DM4310_KD_MAX       5.0f

/**
 * @brief 注入 CAN 发送函数
 */
void motor_dm_set_tx(can_tx_fn_t fn);

/**
 * @brief 清空驱动内部表
 */
void motor_dm_reset(void);

/**
 * @brief 纳管一个 DM4310
 * @return false 表示型号不支持、ID 越界、重复、或模式不是 OFF/MIT
 * @note  成功后会把 m->mode 置为 MOTOR_MODE_MIT 并绑定 ops。
 */
bool motor_dm_attach(motor_t *m);

/**
 * @brief 发送所有控制帧
 * @return 实际发出的帧数
 */
uint8_t motor_dm_flush(void);

/**
 * @brief 已纳管的电机数量
 */
uint16_t motor_dm_count(void);

/**
 * @brief 使能/失能一个 DM4310
 * @note 使能帧：8 字节 0xFF...0xFC；失能帧：8 字节 0xFF...0xFD
 */
bool motor_dm_enable(motor_t *m, bool on);

#ifdef __cplusplus
}
#endif

#endif /* MODULES_MOTOR_MOTOR_DM_H */
