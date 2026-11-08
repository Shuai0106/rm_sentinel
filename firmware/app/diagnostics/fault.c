/**
  ******************************************************************************
  * @file    fault.c
  * @brief   硬件异常现场捕获
  *
  * @note    这里【不能】使用 HAL、DMA、printf、RTOS —— 系统已经处于未定义状态，
  *          任何依赖状态的调用都可能二次崩溃或死等。
  *          所以：直接读内核寄存器 + 直接写 USART1 数据寄存器。
  *
  *          停机后拿 PC 值做：
  *              arm-none-eabi-addr2line -e rm_sentinel.elf -f -C 0x0800xxxx
  ******************************************************************************
  */
#include "fault.h"
#include "uart_drv.h"

/* CMSIS 内核寄存器（SCB / __get_LR / __get_MSP 等）由 main.h 引入 */
#include "main.h"

#include <stddef.h>

/* ---------------------------------------------------------------------------
 *  FPCCR：惰性压栈状态。bit0 = LSPACT
 *  CMSIS 各版本是否导出这个宏不一致，这里直接用地址，避免依赖版本
 * ------------------------------------------------------------------------ */
#define FAULT_FPU_FPCCR_ADDR    (0xE000EF34UL)
#define FAULT_FPCCR_LSPACT      (1UL << 0)

/* EXC_RETURN bit4：0 = 压了 FP 上下文（扩展帧），1 = 基本帧 */
#define FAULT_EXC_RETURN_FP     (1UL << 4)
/* EXC_RETURN bit2：1 = 使用 PSP，0 = 使用 MSP */
#define FAULT_EXC_RETURN_PSP    (1UL << 2)

/* 基本帧 8 字 + FP 扩展 18 字 = 26 字 = 0x68 字节；基本帧起点在 +0x48 */
#define FAULT_FP_FRAME_OFFSET   0x48U

/** 1 = 停机（等调试器）；0 = 打印后复位继续跑（现场模式） */
#ifndef FAULT_HALT_ON_ERROR
#define FAULT_HALT_ON_ERROR     1
#endif

/* ------------------------- 极简格式化（不用 printf） ---------------------- */

static uint32_t app_str(char *dst, uint32_t pos, uint32_t cap, const char *s)
{
    while ((*s != '\0') && (pos + 1U < cap))
    {
        dst[pos] = *s;
        pos++;
        s++;
    }
    return pos;
}

static uint32_t app_hex32(char *dst, uint32_t pos, uint32_t cap, uint32_t v)
{
    static const char digits[] = "0123456789ABCDEF";
    int shift;

    pos = app_str(dst, pos, cap, "0x");
    for (shift = 28; shift >= 0; shift -= 4)
    {
        if (pos + 1U >= cap)
        {
            break;
        }
        dst[pos] = digits[(v >> shift) & 0xFU];
        pos++;
    }
    return pos;
}

static void fault_flush(char *buf, uint32_t pos)
{
    buf[pos] = '\0';
    uart_debug_puts_blocking(buf);
}

/* --------------------------- 现场寄存器读取 ------------------------------- */

static uint32_t fault_frame_ptr(uint32_t exc_return)
{
    uint32_t sp;
    uint32_t fpccr;

    sp = ((exc_return & FAULT_EXC_RETURN_PSP) != 0U) ? __get_PSP() : __get_MSP();

    /* FP 上下文已压栈时，基本帧在 SP + 0x48。
     * 若 LSPACT 置位，说明 FP 惰性压栈尚未发生，基本帧就在 SP。 */
    fpccr = *(volatile uint32_t *)FAULT_FPU_FPCCR_ADDR;
    if (((exc_return & FAULT_EXC_RETURN_FP) == 0U) &&
        ((fpccr & FAULT_FPCCR_LSPACT) == 0U))
    {
        sp += FAULT_FP_FRAME_OFFSET;
    }

    return sp;
}

static void fault_dump_frame(const char *name, uint32_t exc_return)
{
    volatile uint32_t *frame;
    char  buf[96];
    uint32_t n;

    frame = (volatile uint32_t *)fault_frame_ptr(exc_return);

    /* 【必守】Cortex-M 异常栈帧顺序（无 FPU 时）：
     *         frame[0]=R0  [1]=R1  [2]=R2  [3]=R3  [4]=R12
     *         [5]=LR       [6]=PC  [7]=xPSR                       */
    n = 0;
    n = app_str(buf, n, sizeof(buf), "[ERROR] fault: ---- frame ----\r\n");
    fault_flush(buf, n);

    n = 0;
    n = app_str(buf, n, sizeof(buf), "[ERROR] fault: R0=");
    n = app_hex32(buf, n, sizeof(buf), frame[0]);
    n = app_str(buf, n, sizeof(buf), " R1=");
    n = app_hex32(buf, n, sizeof(buf), frame[1]);
    n = app_str(buf, n, sizeof(buf), " R2=");
    n = app_hex32(buf, n, sizeof(buf), frame[2]);
    n = app_str(buf, n, sizeof(buf), " R3=");
    n = app_hex32(buf, n, sizeof(buf), frame[3]);
    n = app_str(buf, n, sizeof(buf), "\r\n");
    fault_flush(buf, n);

    n = 0;
    n = app_str(buf, n, sizeof(buf), "[ERROR] fault: R12=");
    n = app_hex32(buf, n, sizeof(buf), frame[4]);
    n = app_str(buf, n, sizeof(buf), " LR=");
    n = app_hex32(buf, n, sizeof(buf), frame[5]);
    n = app_str(buf, n, sizeof(buf), " PC=");
    n = app_hex32(buf, n, sizeof(buf), frame[6]);
    n = app_str(buf, n, sizeof(buf), " xPSR=");
    n = app_hex32(buf, n, sizeof(buf), frame[7]);
    n = app_str(buf, n, sizeof(buf), "\r\n");
    fault_flush(buf, n);

    n = 0;
    n = app_str(buf, n, sizeof(buf), "[ERROR] fault: SP=");
    n = app_hex32(buf, n, sizeof(buf), (uint32_t)frame);
    n = app_str(buf, n, sizeof(buf), " EXC_RETURN=");
    n = app_hex32(buf, n, sizeof(buf), exc_return);
    n = app_str(buf, n, sizeof(buf), "\r\n");
    fault_flush(buf, n);

    (void)name;
}

static void fault_dump_regs(void)
{
    char     buf[96];
    uint32_t n;
    uint32_t cfsr = SCB->CFSR;

    n = 0;
    n = app_str(buf, n, sizeof(buf), "[ERROR] fault: CFSR=");
    n = app_hex32(buf, n, sizeof(buf), cfsr);
    n = app_str(buf, n, sizeof(buf), " HFSR=");
    n = app_hex32(buf, n, sizeof(buf), SCB->HFSR);
    n = app_str(buf, n, sizeof(buf), "\r\n");
    fault_flush(buf, n);

    n = 0;
    n = app_str(buf, n, sizeof(buf), "[ERROR] fault: MMFAR=");
    n = app_hex32(buf, n, sizeof(buf), SCB->MMFAR);
    n = app_str(buf, n, sizeof(buf), " BFAR=");
    n = app_hex32(buf, n, sizeof(buf), SCB->BFAR);
    n = app_str(buf, n, sizeof(buf), "\r\n");
    fault_flush(buf, n);

    n = 0;
    n = app_str(buf, n, sizeof(buf), "[ERROR] fault: flags=");
    if ((cfsr & SCB_CFSR_MMARVALID_Msk) != 0U)  { n = app_str(buf, n, sizeof(buf), "MMARVALID "); }
    if ((cfsr & SCB_CFSR_BFARVALID_Msk) != 0U)  { n = app_str(buf, n, sizeof(buf), "BFARVALID "); }
    if ((cfsr & SCB_CFSR_IBUSERR_Msk) != 0U)    { n = app_str(buf, n, sizeof(buf), "IBUSERR ");   }
    if ((cfsr & SCB_CFSR_PRECISERR_Msk) != 0U)  { n = app_str(buf, n, sizeof(buf), "PRECISERR "); }
    if ((cfsr & SCB_CFSR_IMPRECISERR_Msk) != 0U){ n = app_str(buf, n, sizeof(buf), "IMPRECISERR "); }
    if ((cfsr & SCB_CFSR_UNSTKERR_Msk) != 0U)   { n = app_str(buf, n, sizeof(buf), "UNSTKERR ");  }
    if ((cfsr & SCB_CFSR_STKERR_Msk) != 0U)     { n = app_str(buf, n, sizeof(buf), "STKERR ");   }
    /* CFSR bit20 = UsageFault STKOF（栈溢出）。部分 CMSIS 版本未导出该宏，用原始位 */
    if ((cfsr & (1UL << 20)) != 0U)             { n = app_str(buf, n, sizeof(buf), "STACK_OVERFLOW "); }
    if ((cfsr & SCB_CFSR_UNDEFINSTR_Msk) != 0U) { n = app_str(buf, n, sizeof(buf), "UNDEFINSTR "); }
    if ((cfsr & SCB_CFSR_INVSTATE_Msk) != 0U)   { n = app_str(buf, n, sizeof(buf), "INVSTATE ");  }
    if ((cfsr & SCB_CFSR_INVPC_Msk) != 0U)      { n = app_str(buf, n, sizeof(buf), "INVPC ");     }
    if ((cfsr & SCB_CFSR_NOCP_Msk) != 0U)       { n = app_str(buf, n, sizeof(buf), "NOCP ");      }
    if ((cfsr & SCB_CFSR_UNALIGNED_Msk) != 0U)  { n = app_str(buf, n, sizeof(buf), "UNALIGNED "); }
    if ((cfsr & SCB_CFSR_DIVBYZERO_Msk) != 0U)  { n = app_str(buf, n, sizeof(buf), "DIVBYZERO "); }
    n = app_str(buf, n, sizeof(buf), "\r\n");
    fault_flush(buf, n);
}

static void fault_stop(void)
{
    char     buf[64];
    uint32_t n = 0;

    n = app_str(buf, n, sizeof(buf), "[ERROR] fault: halted\r\n");
    fault_flush(buf, n);

#if (FAULT_HALT_ON_ERROR == 1)
    for (;;)
    {
        /* 停机等调试器；看门狗会在此复位（若已启用） */
    }
#else
    NVIC_SystemReset();
#endif
}

/* ------------------------------- 对外接口 -------------------------------- */

void fault_init(void)
{
    /* 打开独立异常，比全部归到 HardFault 好定位 */
    SCB->SHCSR |= SCB_SHCSR_MEMFAULTENA_Msk
                | SCB_SHCSR_BUSFAULTENA_Msk
                | SCB_SHCSR_USGFAULTENA_Msk;
}

void fault_handler_entry(uint32_t exc_return)
{
    uart_debug_puts_blocking("\r\n[ERROR] fault: ==== HardFault ====\r\n");

    fault_dump_regs();
    fault_dump_frame("HardFault", exc_return);
    fault_stop();
}

void fault_handler_entry_other(const char *name, uint32_t exc_return)
{
    char     buf[64];
    uint32_t n = 0;

    n = app_str(buf, n, sizeof(buf), "\r\n[ERROR] fault: ==== ");
    n = app_str(buf, n, sizeof(buf), (name != NULL) ? name : "Fault");
    n = app_str(buf, n, sizeof(buf), " ====\r\n");
    fault_flush(buf, n);

    fault_dump_regs();
    fault_dump_frame(name, exc_return);
    fault_stop();
}
