/**
  ******************************************************************************
  * @file    can_drv.h
  * @brief   CAN1/CAN2 收发驱动（基于 STM32 HAL，应用层薄封装）
  *
  * 职责
  *   - 配置两个 CAN 的过滤器（CAN1 用 bank 0，CAN2 用 bank 14）并启动
  *   - 提供与 can_tx_fn_t 完全匹配的发送函数 can_drv_tx()
  *   - 在 Rx FIFO0 中断里把帧放入环形队列，不在中断里做电机解析
  *   - 给主循环/任务提供 can_drv_receive() 取帧
  *
  * 依赖
  *   stm32f4xx_hal_can 与 CubeMX 生成的 can.c/can.h。
  *   本文件属于 drivers 层，不包含任何电机型号 / 控制逻辑。
  *
  * 注意
  *   - 发送在邮箱满时立即返回 false，不阻塞；调用方（motor_xxx_flush）
  *     会统计实际发出的帧数。
  *   - 接收队列是单生产者（中断）单消费者（主循环/任务），
  *     head/tail 用 volatile；队列满时丢帧并计数。
  ******************************************************************************
  */
#ifndef DRIVERS_CAN_CAN_DRV_H
#define DRIVERS_CAN_CAN_DRV_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/** 接收队列深度（必须为 2 的幂） */
#define CAN_DRV_RX_QUEUE_SIZE   64U

/**
 * @brief 一条收到的标准数据帧
 */
typedef struct
{
    uint8_t  bus;       /**< 1 = CAN1，2 = CAN2 */
    uint16_t id;        /**< 11 位标准帧 ID */
    uint8_t  len;       /**< DLC（0~8） */
    uint8_t  data[8];
} can_rx_frame_t;

/**
 * @brief 初始化过滤器、启动 CAN1/CAN2、打开 Rx FIFO0 中断
 * @return false 表示过滤器配置或启动失败
 * @note  必须在 CubeMX 的 MX_CAN1_Init()/MX_CAN2_Init() 之后调用
 */
bool can_drv_init(void);

/**
 * @brief 发送一帧标准数据帧（函数签名与 can_tx_fn_t 一致）
 * @param bus    1 = CAN1，2 = CAN2
 * @param std_id 11 位标准帧 ID
 * @param data   数据
 * @param len    0~8
 * @return true 表示已成功交给发送邮箱
 */
bool can_drv_tx(uint8_t bus, uint16_t std_id,
                const uint8_t *data, uint8_t len);

/**
 * @brief 从接收队列取一帧
 * @return true 表示取到一帧
 * @note  在主循环或任务里调用，不要在中断里调用
 */
bool can_drv_receive(can_rx_frame_t *out);

/**
 * @brief 接收队列溢出丢弃的帧数（诊断用）
 */
uint32_t can_drv_rx_drop_count(void);

#ifdef __cplusplus
}
#endif

#endif /* DRIVERS_CAN_CAN_DRV_H */
