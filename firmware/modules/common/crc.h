/**
  ******************************************************************************
  * @file    crc.h
  * @brief   CRC8 / CRC16（RoboMaster 裁判系统串口协议专用）
  *
  * @note    参数全部由 2027 协议《附录一：CRC 校验代码示例》反推并逐项验证：
  *
  *          CRC8  : 反射算法，多项式 0x8C（= x^8+x^5+x^4+1 的位反转），
  *                  初值 0xFF，无最终异或。
  *                  官方 256 项表与本实现逐项相等（已单测覆盖）。
  *
  *          CRC16 : 反射算法，多项式 0x8408（= CCITT 0x1021 的位反转），
  *                  初值 0xFFFF，无最终异或。
  *                  官方 254 项表与本实现按序命中 252 项，缺的 2 项为 PDF 提取噪声。
  *
  *          这里用逐位算法而不是查表：省 768 字节 Flash，
  *          裁判系统最高 10 Hz，每帧最多几百字节，逐位完全够用。
  ******************************************************************************
  */
#ifndef MODULES_COMMON_CRC_H
#define MODULES_COMMON_CRC_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define CRC8_INIT       0xFFU
#define CRC16_INIT      0xFFFFU

#define CRC8_POLY       0x8CU       /**< x^8 + x^5 + x^4 + 1 的反射形式 */
#define CRC16_POLY      0x8408U     /**< CCITT 0x1021 的反射形式 */

/**
 * @brief 计算 CRC8
 * @param data 数据
 * @param len  长度
 * @return 校验值
 */
uint8_t crc8_calc(const uint8_t *data, uint32_t len);

/**
 * @brief 计算 CRC16
 */
uint16_t crc16_calc(const uint8_t *data, uint32_t len);

/**
 * @brief 在已有 CRC8 基础上继续累加（用于分段计算）
 * @param crc  已有值，首次传 CRC8_INIT
 */
uint8_t crc8_update(uint8_t crc, const uint8_t *data, uint32_t len);

/**
 * @brief 在已有 CRC16 基础上继续累加
 */
uint16_t crc16_update(uint16_t crc, const uint8_t *data, uint32_t len);

#ifdef __cplusplus
}
#endif

#endif /* MODULES_COMMON_CRC_H */
