/**
  ******************************************************************************
  * @file    can_tx.h
  * @brief   CAN 发送回调接口
  *
  * 职责
  *   给驱动层一个「发一帧标准帧」的能力，但不让它依赖 HAL。
  *   真正的 HAL 实现在 drivers/can/can_drv.c 里，通过 motor_dji_set_tx() 注入。
  *
  * 为什么这样设计
  *   电机驱动的价值全在「帧怎么拼」和「反馈怎么解」。
  *   如果驱动直接调 HAL_CAN_AddTxMessage，它就没法在 PC 上测试，
  *   而这两件事恰恰是最容易错、最需要测的。
  *   把「发送」抽成一个函数指针之后，测试里注入一个记录器就能验帧内容。
  ******************************************************************************
  */
#ifndef MODULES_MOTOR_CAN_TX_H
#define MODULES_MOTOR_CAN_TX_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 发送一帧标准帧（11 位 ID）
 * @param can_bus  总线编号
 * @param std_id   标准帧 ID
 * @param data     数据指针
 * @param len      数据长度（<= 8）
 * @return true 表示已送入发送邮箱
 */
typedef bool (*can_tx_fn_t)(uint8_t can_bus, uint16_t std_id,
                            const uint8_t *data, uint8_t len);

#ifdef __cplusplus
}
#endif

#endif /* MODULES_MOTOR_CAN_TX_H */
