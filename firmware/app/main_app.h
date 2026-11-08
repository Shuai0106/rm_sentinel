/**
  ******************************************************************************
  * @file    main_app.h
  * @brief   应用层入口 —— 由 Core/Src/main.c 的 USER CODE 区调用
  *
  * @note    判据：CubeMX 重新生成 main.c 后，工程仍能编过且不需要 merge。
  *          所以业务逻辑一律不写进 main.c，只留 app_init() / app_run() 两个钩子。
  ******************************************************************************
  */
#ifndef APP_MAIN_APP_H
#define APP_MAIN_APP_H

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 应用初始化
 * @note  在 HAL_Init() / SystemClock_Config() / MX_xxx_Init() 之后调用一次
 */
void app_init(void);

/**
 * @brief 应用主循环体
 * @note  在 while(1) 中反复调用。
 *        引入 FreeRTOS 之前它是唯一的主循环；引入之后改为启动调度器。
 */
void app_run(void);

/**
 * @brief 通过调试串口打印构建信息（版本 + git hash + 板型）
 */
void app_print_build_info(void);

#ifdef __cplusplus
}
#endif

#endif /* APP_MAIN_APP_H */
