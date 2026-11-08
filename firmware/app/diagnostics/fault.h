/**
  ******************************************************************************
  * @file    fault.h
  * @brief   硬件异常现场捕获（准则 §5：必须实现 HardFault，死机能反查源码行）
  ******************************************************************************
  */
#ifndef APP_DIAGNOSTICS_FAULT_H
#define APP_DIAGNOSTICS_FAULT_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 打开 MemManage / BusFault / UsageFault 独立异常
 * @note  默认只有 HardFault。打开之后，越界/未对齐/未定义指令会走各自的
 *        handler，诊断信息比 HardFault 精确得多。必须在 main 早期调用。
 */
void fault_init(void);

/**
 * @brief 异常现场入口
 * @param exc_return 进入异常时硬件写入 LR 的 EXC_RETURN 值
 * @note  不返回
 */
void fault_handler_entry(uint32_t exc_return);

/**
 * @brief MemManage / BusFault / UsageFault 的公共入口
 */
void fault_handler_entry_other(const char *name, uint32_t exc_return);

/**
 * @brief 读取 EXC_RETURN
 * @note  必须在异常 handler 内、且在调用任何函数之前读取，
 *        否则 LR 会被 BL 指令覆盖成返回地址。
 */
#define FAULT_READ_EXC_RETURN()                                             \
    ({                                                                      \
        uint32_t _exc_ret;                                                  \
        __asm volatile ("MOV %0, lr" : "=r" (_exc_ret));                    \
        _exc_ret;                                                           \
    })

/**
 * @brief 在 CubeMX 生成的 *_IRQHandler 里用这一行接进来
 */
#define FAULT_ENTER()               fault_handler_entry(FAULT_READ_EXC_RETURN())
#define FAULT_ENTER_OTHER(name)     fault_handler_entry_other((name), FAULT_READ_EXC_RETURN())

#ifdef __cplusplus
}
#endif

#endif /* APP_DIAGNOSTICS_FAULT_H */
