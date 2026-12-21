/**
  ******************************************************************************
  * @file    can_id_map.h
  * @brief   云台板 CAN 总线 ID 分配（唯一出处）
  *
  * 为什么要集中管理
  *   四种电机的 ID 空间会互相侵占，冲突不会报错，只会表现为
  *   「某个电机偶尔不响应」或「反馈数据错乱」，极难定位。
  *   所以所有 CAN ID 只允许在这里定义，驱动里一律引用宏。
  *
  * 两条已经踩过的坑（写在这里，防止以后有人"顺手改一下"）
  *
  *   坑 1：GM6020 与 M3508 的反馈 ID 重叠
  *     M3508  ID 1~8   ->  反馈 0x201~0x208
  *     GM6020 ID 1~7   ->  反馈 0x205~0x20B
  *                         ^^^^^^^^ 0x205~0x208 重叠
  *     约束：**M3508 只能用 ID 1~4**（0x201~0x204），0x205 以上留给 GM6020。
  *
  *   坑 2：0x1FF 有两种含义
  *     M3508  ID 5~8 -> 0x1FF 是电流控制帧
  *     GM6020 ID 1~4 -> 0x1FF 是电压控制帧
  *     同一个 ID、两种解释。本工程通过「M3508 只用 1~4」彻底避开，
  *     即 M3508 走 0x200，GM6020 走 0x1FF，两条指令帧互不干扰。
  *
  * 波特率
  *   全线统一 1 Mbps。大然 PD-01-45D 出厂 250 kbps，
  *   必须在接总线之前用其上位机单独改成 1 Mbps。
  ******************************************************************************
  */
#ifndef CONFIG_CAN_ID_MAP_H
#define CONFIG_CAN_ID_MAP_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ==========================================================================
 *  总线划分
 * ========================================================================== */

/**
 * 总线划分（手工预留：底层 can 编号 1 = CAN1，2 = CAN2）
 *
 *   CAN1（PD0/PD1，2-pin）：达妙 DM4310 ×2 + 大然 PD-01-45D
 *   CAN2（PB5/PB6，4-pin）：大疆 GM6020 + M3508 ×2 + M2006
 *
 * 两条线都必须是 1 Mbps。
 */
#define CAN_BUS_DM_DR               1U   /* CAN1：达妙 + 大然 */
#define CAN_BUS_DJI                 2U   /* CAN2：大疆 */

/** 兼容旧单总线测试的默认值；新配置请用上面的两个宏 */
#define CAN_BUS_MOTOR               1U

/* ==========================================================================
 *  达妙 DM4310（MIT 模式）
 *
 *  报文 ID = 电机 CAN_ID（MIT 模式基址 0x000）
 *  反馈帧 ID = 该电机设置的 Master_ID
 *  Master_ID 必须逐个不同，否则两路反馈会互相覆盖。
 * ========================================================================== */

/** 大 YAW */
#define CANID_DM_YAW_BIG            0x001U
#define CANID_DM_YAW_BIG_FB         0x011U

/** 云台放倒/支撑关节 */
#define CANID_DM_FOLD               0x002U
#define CANID_DM_FOLD_FB            0x012U

/* ==========================================================================
 *  大疆（C620 / GM6020）
 *
 *  反馈帧：ID 号决定，见下方各电机
 *  控制帧：一帧打包四个电机的指令，因此同一组的电机共用控制帧 ID
 * ========================================================================== */

/** M3508 电流控制帧：电机 ID 1~4 */
#define CANID_DJI_CURRENT_1_4       0x200U
/** M3508 电流控制帧：电机 ID 5~8（本工程不用，避免与 GM6020 电压帧冲突） */
#define CANID_DJI_CURRENT_5_8       0x1FFU
/** GM6020 电压控制帧：电机 ID 1~4（0x1FF） */
#define CANID_DJI_VOLTAGE_1_4       0x1FFU
/** GM6020 电压控制帧：电机 ID 5~7（0x2FF） */
#define CANID_DJI_VOLTAGE_5_7       0x2FFU
/** GM6020 电流控制帧：电机 ID 1~4（0x1FE；需 Assistant 打开电流环开关） */
#define CANID_GM6020_CURRENT_1_4    0x1FEU
/** GM6020 电流控制帧：电机 ID 5~7（0x2FE） */
#define CANID_GM6020_CURRENT_5_7    0x2FEU

/** 小 YAW：GM6020，电机 ID = 1 */
#define CANID_GM6020_YAW_SMALL      1U
#define CANID_GM6020_YAW_SMALL_FB   0x205U

/** 摩擦轮左：M3508，C620 ID = 1 */
#define CANID_M3508_FRIC_L          1U
#define CANID_M3508_FRIC_L_FB       0x201U

/** 摩擦轮右：M3508，C620 ID = 2 */
#define CANID_M3508_FRIC_R          2U
#define CANID_M3508_FRIC_R_FB       0x202U

/** 拨弹盘：M2006，C610 ID = 3（与 M3508 共用 0x200 电流帧） */
#define CANID_M2006_FEED            3U
#define CANID_M2006_FEED_FB         0x203U

/* ==========================================================================
 *  大然 PD-01-45D（PITCH）
 *
 *  帧 ID = (CAN_ID << 5) | CMD_ID
 *  CAN_ID 取 20 -> 0x280 ~ 0x29F，避开达妙(0x00x/0x01x)与大疆(0x1FF/0x200/0x20x)
 * ========================================================================== */

/** 大然 CAN_ID（需在其上位机里设置成这个值） */
#define CANID_DR_PITCH              20U
/** 帧 ID 基址：实际发送时还要或上 CMD_ID */
#define CANID_DR_PITCH_BASE         ((uint16_t)((uint16_t)CANID_DR_PITCH << 5))
/** 参数读取响应帧 ID（CMD_ID = 0x1E） */
#define CANID_DR_PITCH_FB           ((uint16_t)(CANID_DR_PITCH_BASE | 0x1EU))

/* ==========================================================================
 *  跨电机校验（编译期）
 * ========================================================================== */

#if (CANID_DM_YAW_BIG == CANID_DM_FOLD)
#error "两个达妙电机不能使用相同的 CAN_ID"
#endif

#if (CANID_DM_YAW_BIG_FB == CANID_DM_FOLD_FB)
#error "两个达妙电机不能使用相同的 Master_ID"
#endif

#if (CANID_M3508_FRIC_L_FB > 0x204U) || (CANID_M3508_FRIC_R_FB > 0x204U)
#error "M3508 的 ID 只能用 1~4，否则反馈 ID 会与 GM6020 的 0x205~0x20B 重叠"
#endif

#if (CANID_M2006_FEED_FB > 0x204U)
#error "M2006 的 ID 只能用 1~4，否则反馈 ID 会与 GM6020 重叠"
#endif

#if (CANID_M2006_FEED_FB == CANID_M3508_FRIC_L_FB) || \
    (CANID_M2006_FEED_FB == CANID_M3508_FRIC_R_FB)
#error "M2006 与 M3508 的反馈 ID 不能重复"
#endif

#ifdef __cplusplus
}
#endif

#endif /* CONFIG_CAN_ID_MAP_H */
