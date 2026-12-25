/**
  ******************************************************************************
  * @file    motor_drrobot.h
  * @brief   大然 DrEmpower PD-01-45D 驱动（CAN）
  *
  * 职责
  *   1. set_angle mode=0（CMD_ID=0x19）：角度(°) + 速度 + 输入滤波带宽
  *   2. read_property（CMD_ID=0x1E）：轮询输出轴角度/转速/力矩/温度
  *   3. 系统急停（CMD_ID=0x08, order_num=0x06）
  *
  * 对外接口
  *   motor_drrobot_set_tx()   注入 CAN 发送函数
  *   motor_drrobot_attach()   纳管一个 PD-01-45D
  *   motor_drrobot_flush()    每周期发送位置指令（非 POSITION 模式发急停）
  *   motor_drrobot_poll()     每周期调用，轮询反馈参数
  *   motor_drrobot_estop()    主动急停
  *
  * 依赖
  *   motor.h、can_tx.h。无 HAL、无 RTOS，可在 PC 上测试。
  *
  * 帧 ID 约定
  *   帧 ID = (CAN_ID << 5) | CMD_ID
  *   motor_t.ctrl_id 填 **基址**（CAN_ID << 5），例如 PITCH 的 0x280。
  *   驱动内部再或上 CMD_ID（0x19 / 0x1E / 0x08）。
  *   attach 时会把 fb_id 设为 (基址 | 0x1E)，供 motor_mgr 分发参数响应。
  *
  * 单位与量纲（依据《大然机器人智能一体化关节电机通讯协议-240627》附录）
  *   - 协议角度是 °，本工程 motor_state.pos_rad 是 rad
  *   - 协议转速是 r/min，motor_state.vel_rad_s 是 rad/s
  *   - 协议力矩是 Nm，motor_state.torque_nm 是 Nm
  *   - 参数读取返回：data[4..7] 为 float32 小端（示例见协议 5/18 页）
  *
  * 注意
  *   - 该驱动只做位置模式；motor_set() 的目标按弧度给，
  *     flush 时转换为协议要求的度。
  *   - mode=0 时输入滤波带宽应为指令发送频率的一半（协议要求）。
  *     默认按 500 Hz 指令频率取 250 Hz，见 MOTOR_DRROBOT_FILTER_BW_HZ。
  *   - 协议默认波特率 250 kbps，接总线前需改成 1 Mbps（与其它电机一致）。
  ******************************************************************************
  */
#ifndef MODULES_MOTOR_MOTOR_DRROBOT_H
#define MODULES_MOTOR_MOTOR_DRROBOT_H

#include <stdint.h>
#include <stdbool.h>

#include "motor.h"
#include "can_tx.h"

#ifdef __cplusplus
extern "C" {
#endif

/** 最多管理多少个大然电机 */
#define MOTOR_DRROBOT_MAX   4U

/** mode=0 角度输入滤波带宽（物理值 Hz）。建议等于指令发送频率的一半。 */
#define MOTOR_DRROBOT_FILTER_BW_HZ   250.0f

/** 参数地址（附录二） */
#define DR_ADDR_MOTOR_TEMP      37002U
#define DR_ADDR_BOARD_TEMP      36002U
#define DR_ADDR_ANGLE           38001U
#define DR_ADDR_SPEED           38002U
#define DR_ADDR_TORQUE          38003U

/**
 * @brief 注入 CAN 发送函数
 */
void motor_drrobot_set_tx(can_tx_fn_t fn);

/**
 * @brief 清空驱动内部表
 */
void motor_drrobot_reset(void);

/**
 * @brief 纳管一个 DrEmpower 关节
 * @return false 表示型号不支持、基址非法、重复、或模式不是 OFF/POSITION
 */
bool motor_drrobot_attach(motor_t *m);

/**
 * @brief 发送位置指令；mode 不是 POSITION 时发送急停帧
 * @return 实际发出的帧数
 */
uint8_t motor_drrobot_flush(void);

/**
 * @brief 已纳管的电机数量
 */
uint16_t motor_drrobot_count(void);

/**
 * @brief 周期调用：轮询角度/转速/力矩/温度
 * @param now_ms 当前毫秒时间戳（用于限速和超时）
 */
void motor_drrobot_poll(uint32_t now_ms);

/**
 * @brief 急停（系统控制指令 CMD_ID=0x08, order_num=0x06）
 * @note  官方库：急停后电机进入 IDLE 待机 + ERROR_ESTOP_REQUESTED，
 *        不再响应 set_angle/speed/torque，必须 clear_error 后 set_mode=2 才能恢复。
 */
bool motor_drrobot_estop(motor_t *m);

/**
 * @brief 清除错误标志（系统指令 0x08 / order_num=0x04）
 */
bool motor_drrobot_clear_error(motor_t *m);

/**
 * @brief 写属性 AXIS_STATE(30003)=8，进入闭环控制模式
 */
bool motor_drrobot_set_closed_loop(motor_t *m);

/**
 * @brief 急停/错误后的恢复：clear_error -> AXIS_STATE=8
 * @note  只恢复闭环，不发目标；调用后必须重新 motor_set()。
 */
bool motor_drrobot_recover(motor_t *m);

/* 调试用属性读写（没有 USB-CAN 时，通过主控 UART 桥接）。仅 PITCH 未运行时使用。 */
bool motor_drrobot_request_property(motor_t *m, uint16_t addr, uint32_t now_ms);
bool motor_drrobot_take_property(motor_t *m, uint16_t *addr, float *value);
void motor_drrobot_cancel_property(motor_t *m);
bool motor_drrobot_write_property_f32(motor_t *m, uint16_t addr, float value, uint32_t now_ms);
bool motor_drrobot_save_config(motor_t *m);

#ifdef __cplusplus
}
#endif

#endif /* MODULES_MOTOR_MOTOR_DRROBOT_H */
