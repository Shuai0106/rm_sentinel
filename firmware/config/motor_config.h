/**
  ******************************************************************************
  * @file    motor_config.h
  * @brief   S1 电机配置表（总线 / ID / 模式 / 方向 / 限位 / 减速比）
  *
  * 这是 7 个电机配置的唯一出处。app 启动时调用 motor_config_init_all()
  * 把全部电机挂到各厂商驱动并登记到 motor_mgr；只初始化其中一部分时
  * 可以用 motor_config_init_mask()。
  *
  * 字段约定（与 motor.h 一致）
  *   - can_bus / ctrl_id / fb_id 全部来自 can_id_map.h，不在这里另写数字。
  *   - mode 是该电机的控制单位：
  *       DM4310  -> MIT      位置 rad，速度 rad/s，力矩 N·m
  *       GM6020  -> CURRENT  电流 A（0x1FE，需 Assistant 打开电流环开关）
  *                  VOLTAGE  电压 V（0x1FF，电流环关闭时）
  *       M3508   -> CURRENT  电流 A
  *       M2006   -> CURRENT  电流 A
  *       PD-01   -> POSITION 位置 rad（驱动内部转成协议的角度 °）
  *   - dir：+1 = 驱动器原生正方向；-1 = 取反。
  *     S1 上板时先用小指令确认实际转向，再回来改这张表。
  *   - limit_min/limit_max：motor_set()/motor_set_mit() 对位置/指令的钳位，
  *     单位随 mode。这里填的是电气/协议安全范围；机构的机械软限位
  *     属于 S2（gimbal/dual_yaw），不在本表。
  *   - gear_ratio：填给驱动实际使用的折算系数。
  *       M3508 = 3591/187 ≈ 19.2032（转子 -> 输出轴）
  *       M2006 = 36（转子 -> 输出轴）
  *       GM6020 = 1（直驱）
  *       DM4310 / PD-01-45D：协议反馈本身就是输出轴物理量，
  *         驱动不再除减速比，所以这里填 1.0（PD-01 内部机械减速比 36:1）。
  ******************************************************************************
  */
#ifndef CONFIG_MOTOR_CONFIG_H
#define CONFIG_MOTOR_CONFIG_H

#include <stdint.h>
#include <stdbool.h>

#include "motor.h"

#ifdef __cplusplus
extern "C" {
#endif

/** 配置表里的电机数量 */
#define MOTOR_CFG_COUNT   7U

/**
 * @brief 电机配置项编号
 */
typedef enum
{
    MOTOR_CFG_BIG_YAW = 0,   /**< CAN1 达妙 DM4310 大 YAW（ID1/0x11，待配置） */
    MOTOR_CFG_FOLD,          /**< CAN1 达妙 DM4310 放倒/支撑（ID2/0x12） */
    MOTOR_CFG_PITCH,         /**< CAN1 大然 PD-01-45D PITCH（ID20，0x29E） */
    MOTOR_CFG_SMALL_YAW,     /**< CAN2 大疆 GM6020 小 YAW（反馈 0x205） */
    MOTOR_CFG_FRIC_L,        /**< CAN2 大疆 M3508 摩擦轮左（C620 ID1，0x201） */
    MOTOR_CFG_FRIC_R,        /**< CAN2 大疆 M3508 摩擦轮右（C620 ID2，0x202） */
    MOTOR_CFG_FEED           /**< CAN2 大疆 M2006 拨弹盘（C610 ID3，0x203） */
} motor_cfg_id_t;

/**
 * @brief 单个电机的静态配置
 */
typedef struct
{
    const char    *name;
    motor_kind_t   kind;
    uint8_t        can_bus;
    uint16_t       ctrl_id;
    uint16_t       fb_id;
    motor_mode_t   mode;
    float          gear_ratio;
    float          dir;
    float          limit_min;
    float          limit_max;
    uint32_t       timeout_ms;
} motor_cfg_t;

/**
 * @brief 取只读配置；id 越界返回 NULL
 */
const motor_cfg_t *motor_config_get(motor_cfg_id_t id);

/**
 * @brief 取该配置对应的 motor_t 实例（静态存储；未初始化时 ops == NULL）
 */
motor_t *motor_config_motor(motor_cfg_id_t id);

/**
 * @brief 重置驱动表 + 注册表，然后初始化 id_mask 选中的电机
 * @param id_mask bit n 对应 (motor_cfg_id_t)n
 * @return 成功挂接并登记的数量
 * @note  会先 motor_xxx_reset() + motor_mgr_init()，所以重复调用是安全的。
 *        任一电机挂接/登记失败只影响返回值，不保留半成品（下次调用会重置）。
 */
uint16_t motor_config_init_mask(uint32_t id_mask);

/**
 * @brief 初始化全部 7 个电机
 * @return 成功登记的数量（期望 MOTOR_CFG_COUNT）
 */
uint16_t motor_config_init_all(void);

#ifdef __cplusplus
}
#endif

#endif /* CONFIG_MOTOR_CONFIG_H */
