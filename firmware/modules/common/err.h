/**
  ******************************************************************************
  * @file    err.h
  * @brief   全工程统一错误码（准则 §4.2：禁止魔法数字返回码）
  *
  * @note    错误必须能定位到「模块 + 原因」，不能只返回「失败」。
  *          模块细分时用「模块段 + 基址」，例如 ERR_CAN_BASE = 0x100。
  ******************************************************************************
  */
#ifndef MODULES_COMMON_ERR_H
#define MODULES_COMMON_ERR_H

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 统一错误码
 */
typedef enum
{
    ERR_OK = 0,     /**< 成功 */
    ERR_PARAM,      /**< 入参非法（空指针、越界、超范围） */
    ERR_TIMEOUT,    /**< 超时 */
    ERR_BUSY,       /**< 忙，稍后重试 */
    ERR_NO_DEVICE,  /**< 设备未响应 / 未识别 */
    ERR_CHECKSUM,   /**< 校验失败 */
    ERR_STATE,      /**< 当前状态不允许该操作 */
    ERR_RANGE,      /**< 数值超出允许范围 */
    ERR_NOMEM,      /**< 缓冲区 / 池耗尽 */
    ERR_NOT_READY,  /**< 初始化未完成 */
} err_t;

/* ---------------------------------------------------------------------------
 *  模块段基址：细分错误时用 (ERR_XXX_BASE + 具体原因)
 * ------------------------------------------------------------------------ */
#define ERR_CAN_BASE        0x100
#define ERR_UART_BASE       0x200
#define ERR_REFEREE_BASE    0x300
#define ERR_MOTOR_BASE      0x400
#define ERR_INS_BASE        0x500

#ifdef __cplusplus
}
#endif

#endif /* MODULES_COMMON_ERR_H */
