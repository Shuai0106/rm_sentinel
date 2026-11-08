/**
  ******************************************************************************
  * @file    log.h
  * @brief   分级日志（准则 §5：ERROR / WARN / INFO / DEBUG + 编译期开关）
  *
  * @note    输出格式：[级别] 模块: 消息
  *
  *          模块名由各 .c 文件自己定义（宏在调用点展开，所以可以逐文件覆盖）：
  *              #include "log.h"
  *              #undef  LOG_TAG
  *              #define LOG_TAG "gimbal"
  *
  *          【当前限制】日志是阻塞发送。
  *          引入 RTOS 后必须改为「写环形缓冲 + 低优先级任务搬运」，
  *          禁止在 1 kHz 控制任务里直接打日志。
  ******************************************************************************
  */
#ifndef MODULES_LOG_LOG_H
#define MODULES_LOG_LOG_H

#include <stdint.h>
#include "err.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 级别用宏而不是 enum，因为 #if 只认宏 */
#define LOG_LVL_ERROR   0
#define LOG_LVL_WARN    1
#define LOG_LVL_INFO    2
#define LOG_LVL_DEBUG   3

/**
 * @brief 编译期日志级别：低于此级别的语句会被整段编译掉
 * @note  发布版请改成 LOG_LVL_WARN
 *        可在 CMake 里用 target_compile_definitions 覆盖
 */
#ifndef LOG_COMPILE_LEVEL
#define LOG_COMPILE_LEVEL   LOG_LVL_DEBUG
#endif

/**
 * @brief 默认模块名，各文件可覆盖
 */
#ifndef LOG_TAG
#define LOG_TAG "app"
#endif

/** 单条日志的最大长度（含结尾 0） */
#define LOG_LINE_MAX    128U

/**
 * @brief 初始化日志模块
 */
void log_init(void);

/**
 * @brief 写一条日志（阻塞）
 * @param lvl 级别
 * @param tag 模块名
 * @return err_t
 */
err_t log_printf(uint8_t lvl, const char *tag, const char *fmt, ...);

/* ---- 便捷宏 ------------------------------------------------------------ */
#define LOG_E(...)  log_printf(LOG_LVL_ERROR, LOG_TAG, __VA_ARGS__)

#if (LOG_COMPILE_LEVEL >= LOG_LVL_WARN)
#define LOG_W(...)  log_printf(LOG_LVL_WARN,  LOG_TAG, __VA_ARGS__)
#else
#define LOG_W(...)  ((void)0)
#endif

#if (LOG_COMPILE_LEVEL >= LOG_LVL_INFO)
#define LOG_I(...)  log_printf(LOG_LVL_INFO,  LOG_TAG, __VA_ARGS__)
#else
#define LOG_I(...)  ((void)0)
#endif

#if (LOG_COMPILE_LEVEL >= LOG_LVL_DEBUG)
#define LOG_D(...)  log_printf(LOG_LVL_DEBUG, LOG_TAG, __VA_ARGS__)
#else
#define LOG_D(...)  ((void)0)
#endif

#ifdef __cplusplus
}
#endif

#endif /* MODULES_LOG_LOG_H */
