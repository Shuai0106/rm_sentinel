/**
  ******************************************************************************
  * @file    s1_motor_test.h
  * @brief   S1 单电机安全测试通道（仅 CMake -DRM_S1_TEST_MOTOR=1..7 时编译）
  *
  * APP_S1_TEST_MOTOR 对应 motor_config.h 的 7 个配置顺序：
  *   1 big_yaw(DM4310)  2 fold(DM4310)  3 pitch(PD01)  4 small_yaw(GM6020)
  *   5 fric_l(M3508)    6 fric_r(M3508) 7 feed(M2006)
  ******************************************************************************
  */
#ifndef APP_MODES_S1_MOTOR_TEST_H
#define APP_MODES_S1_MOTOR_TEST_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#ifndef APP_S1_TEST_MOTOR
#define APP_S1_TEST_MOTOR   0
#endif

void s1_test_init(void);
void s1_test_poll(uint32_t now_ms);
void s1_test_tick(uint32_t now_ms);

/** 诊断用：主循环把收到的每一帧交给 S1 通道，缓存选中电机的最近一帧原始数据 */
void s1_test_on_frame(uint8_t bus, uint16_t id, const uint8_t *data, uint8_t len);

#ifdef __cplusplus
}
#endif

#endif /* APP_MODES_S1_MOTOR_TEST_H */
