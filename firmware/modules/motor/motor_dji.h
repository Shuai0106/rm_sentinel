/**
  ******************************************************************************
  * @file    motor_dji.h
  * @brief   大疆 M3508(C620) / M2006(C610) / GM6020 驱动
  *
  * 职责
  *   1. 把「电流（M3508/M2006）」或「电压（GM6020）」指令打包成 4 电机共用的控制帧
  *   2. 解析 8 字节反馈帧，换算成统一单位（输出轴弧度、rad/s、A、℃）
  *   3. 多圈角度累积（0~8191 单圈 -> 连续角度）
  *
  * 对外接口
  *   motor_dji_set_tx()   注入发送函数（必须在使用前调用）
  *   motor_dji_attach()   把电机纳入驱动管理（校验 ID 与控制帧是否匹配）
  *   motor_dji_flush()    每周期调用一次，发送所有控制帧
  *
  * 依赖
  *   motor.h、can_tx.h。无 HAL、无 RTOS，可在 PC 上测试。
  *
  * 为什么不能「每次 set_output 就发一帧」
  *   一帧 8 字节装 4 个电机的指令。
  *   如果每个电机各自发一帧，后发的会覆盖先发的，
  *   表现为「只有最后一个电机的指令生效」。所以必须先收集、再统一发。
  *
  * 帧格式（依据官方手册）
  *   反馈 8 字节（大端，高字节在前；控制帧同样大端）：
  *     [0..1] 机械角度 0~8191
  *     [2..3] 转速 rpm（int16，转子侧）
  *     [4..5] 实际转矩电流（int16）
  *     [6]    温度 ℃（M3508/GM6020）；C610 为 Null
  *     [7]    保留
  *   控制 8 字节：4 个 int16，按电机 ID 顺序排列（ID 1->字节 0..1）
  *
  * 量程（**换电调或改量程必须改这里，并按手册核对**）
  *   M3508：电流 -16384~16384 对应 -20A~20A
  *   M2006：电流 -10000~10000 对应 -10A~10A（C610 手册）
  *   GM6020：电压控制 0x1FF -25000~25000 对应 -25V~25V（1 LSB = 1 mV）
  *          电流控制 0x1FE -16384~16384 对应 -3A~3A（Assistant 电流环开关打开时）
  *          反馈实际转矩电流 -16384~16384 对应 -3A~3A
  *   以上三组常数见下方宏定义（均按官方手册核对过，★）。
  ******************************************************************************
  */
#ifndef MODULES_MOTOR_MOTOR_DJI_H
#define MODULES_MOTOR_MOTOR_DJI_H

#include <stdint.h>
#include <stdbool.h>

#include "motor.h"
#include "can_tx.h"

#ifdef __cplusplus
extern "C" {
#endif

/** 最多管理多少个 DJI 电机 */
#define MOTOR_DJI_MAX   8U

/**
 * @brief 注入 CAN 发送函数
 */
void motor_dji_set_tx(can_tx_fn_t fn);

/**
 * @brief 清空驱动内部表（测试或重新初始化时用）
 */
void motor_dji_reset(void);

/**
 * @brief 把一个电机纳入驱动管理
 * @return false 表示型号不支持、ID 越界、或 ID 与 ctrl_id 不匹配
 * @note  必须在校验通过后调用，避免配置错导致发到错误的总线槽位
 */
bool motor_dji_attach(motor_t *m);

/**
 * @brief 发送所有控制帧
 * @return 实际发出的帧数
 * @note  只有本周期内被 motor_set() 过的电机才会被写入；
 *        没下发过的电机该槽位填 0（即不出力）。
 */
uint8_t motor_dji_flush(void);

/**
 * @brief 只给指定集合里的电机构建/发送控制帧
 * @param motors 电机指针数组（顺序任意，未纳管的指针会被跳过）
 * @param count  数组长度（1~MOTOR_DJI_MAX）
 * @return 实际发出的 CAN 帧数
 * @note  S3 只传 fric_l / fric_r / feed：只发 0x200 一帧，不会顺带驱动
 *        GM6020 小 YAW（0x1FE / 0x1FF）。原 motor_dji_flush() 行为不变。
 *        同一 (总线, 控制帧) 内未选中的槽位填 0。
 */
uint8_t motor_dji_flush_selected(const motor_t *const *motors, uint8_t count);

/**
 * @brief 已纳管的电机数量
 */
uint16_t motor_dji_count(void);

#ifdef __cplusplus
}
#endif

#endif /* MODULES_MOTOR_MOTOR_DJI_H */
