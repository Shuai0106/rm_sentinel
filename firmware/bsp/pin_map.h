/**
  ******************************************************************************
  * @file    pin_map.h
  * @brief   引脚映射表 —— 全工程唯一出处（准则 §1：一个硬件参数只出现一次）
  *
  * @note    本表与 CubeMX 的 .ioc 必须一致。
  *          改接线只改这里 + .ioc，业务代码不动。
  *          标 TODO 的项要在硬件定型后补全（复用功能、上下拉、驱动能力）。
  ******************************************************************************
  */
#ifndef BSP_PIN_MAP_H
#define BSP_PIN_MAP_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ---------------------------------------------------------------------------
 * 调试口
 * ------------------------------------------------------------------------ */
#define PIN_SWDIO_PORT      GPIOA
#define PIN_SWDIO_PIN       GPIO_PIN_13

#define PIN_SWCLK_PORT      GPIOA
#define PIN_SWCLK_PIN       GPIO_PIN_14

/* ---------------------------------------------------------------------------
 * 时钟源
 * TODO: 当前 CubeMX 用的是 HSI（内部 RC，±1%），必须改成 HSE 12 MHz 外部晶振，
 *       否则 CAN 1 Mbps 的位时序误差过大，会随机丢帧。
 * ------------------------------------------------------------------------ */
#define PIN_HSE_IN_PORT     GPIOH
#define PIN_HSE_IN_PIN      GPIO_PIN_0

#define PIN_HSE_OUT_PORT    GPIOH
#define PIN_HSE_OUT_PIN     GPIO_PIN_1

/* ---------------------------------------------------------------------------
 * 调试串口 USART1
 * 依据 RoboMaster 开发板 C 型用户手册：UART1_TX = PA9，UART1_RX = PB7。
 * 注意：当前 CubeMX 的 usart.c 仍把 TX 配在 PB6/PB7；
 *       PB6 是 CAN2_TX，使用 CAN2 前必须在 CubeMX 里把 UART1_TX 改到 PA9。
 * ------------------------------------------------------------------------ */
#define PIN_USART1_TX_PORT  GPIOA
#define PIN_USART1_TX_PIN   GPIO_PIN_9

#define PIN_USART1_RX_PORT  GPIOB
#define PIN_USART1_RX_PIN   GPIO_PIN_7

/* ---------------------------------------------------------------------------
 * CAN 总线（RoboMaster 开发板 C 型手册）
 *   CAN1：2-pin 接口，TX = PD1，RX = PD0
 *   CAN2：4-pin 接口，TX = PB6，RX = PB5
 * ------------------------------------------------------------------------ */
#define PIN_CAN1_TX_PORT    GPIOD
#define PIN_CAN1_TX_PIN     GPIO_PIN_1
#define PIN_CAN1_RX_PORT    GPIOD
#define PIN_CAN1_RX_PIN     GPIO_PIN_0

#define PIN_CAN2_TX_PORT    GPIOB
#define PIN_CAN2_TX_PIN     GPIO_PIN_6
#define PIN_CAN2_RX_PORT    GPIOB
#define PIN_CAN2_RX_PIN     GPIO_PIN_5

/* ---------------------------------------------------------------------------
 * 裁判系统串口 USART6（手册：TX = PG14，RX = PG9）
 * ------------------------------------------------------------------------ */
#define PIN_USART6_TX_PORT  GPIOG
#define PIN_USART6_TX_PIN   GPIO_PIN_14
#define PIN_USART6_RX_PORT  GPIOG
#define PIN_USART6_RX_PIN   GPIO_PIN_9

/* ---------------------------------------------------------------------------
 * TODO 以下外设尚未在 CubeMX 中配置，等硬件定型后补
 *
 *   USART3           DBUS 遥控器
 *   USB_OTG_FS       上位机 CDC
 *   SPI1             BMI088
 *   TIM4 / TIM10     PWM、定时
 * ------------------------------------------------------------------------ */

#ifdef __cplusplus
}
#endif

#endif /* BSP_PIN_MAP_H */
