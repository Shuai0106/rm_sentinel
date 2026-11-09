/**
  ******************************************************************************
  * @file    referee_regs.h
  * @brief   裁判系统命令码、数据长度与解码后的数据结构
  *
  * 职责
  *   把 2027《通信协议》表 1-5 ~ 1-24 的命令码、长度、字段摊成 C 定义。
  *   只放"数据在协议里长什么样"，不放任何解析逻辑。
  *
  * 依据
  *   RoboMaster 2027 机甲大师高校系列赛通信协议 V1.0.0（20261029）
  *   表 1-5  命令码 ID 一览
  *   表 1-6  0x0001  11 B    表 1-8  0x0003  24 B
  *   表 1-10 0x0104  3 B     表 1-12 0x0201  17 B
  *   表 1-13 0x0202  14 B    表 1-14 0x0203  12 B
  *   表 1-15 0x0204  7 B     表 1-17 0x0207  7 B
  *   表 1-18 0x0208  8 B     表 1-21 0x020B  40 B
  *   表 1-23 0x020D  14 B
  *
  * 注意
  *   1. 这里的结构体是**解码后的形式**，不是内存布局。
  *      协议里的裸字节由 decode.c 用显式偏移读取，不走 memcpy 整个结构体
  *      —— 因为 payload 起点是奇数偏移，直接按 float 读会触发 VFP 非对齐异常。
  *   2. 所有多字节字段均为**小端**。
  ******************************************************************************
  */
#ifndef MODULES_PROTOCOL_REFEREE_REGS_H
#define MODULES_PROTOCOL_REFEREE_REGS_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ============================ 命令码 ==================================== */
#define REFEREE_CMD_GAME_STATUS      0x0001U
#define REFEREE_CMD_GAME_RESULT      0x0002U
#define REFEREE_CMD_ROBOT_HP         0x0003U
#define REFEREE_CMD_WARNING          0x0104U
#define REFEREE_CMD_ROBOT_STATUS     0x0201U
#define REFEREE_CMD_POWER_HEAT       0x0202U
#define REFEREE_CMD_ROBOT_POS        0x0203U
#define REFEREE_CMD_BUFF             0x0204U
#define REFEREE_CMD_SHOOT            0x0207U
#define REFEREE_CMD_ALLOWANCE        0x0208U
#define REFEREE_CMD_GROUND_POS       0x020BU
#define REFEREE_CMD_SENTRY_INFO      0x020DU

/* ============================ 数据段长度 ================================ */
#define REFEREE_LEN_GAME_STATUS      11U
#define REFEREE_LEN_GAME_RESULT      1U
#define REFEREE_LEN_ROBOT_HP         24U
#define REFEREE_LEN_WARNING          3U
#define REFEREE_LEN_ROBOT_STATUS     17U
#define REFEREE_LEN_POWER_HEAT       14U
#define REFEREE_LEN_ROBOT_POS        12U
#define REFEREE_LEN_BUFF             7U
#define REFEREE_LEN_SHOOT            7U
#define REFEREE_LEN_ALLOWANCE        8U
#define REFEREE_LEN_GROUND_POS       40U
#define REFEREE_LEN_SENTRY_INFO      14U

/* ============================ 常量 ====================================== */
#define REFEREE_ROBOT_ID_SENTRY_RED          7U
#define REFEREE_ROBOT_ID_SENTRY_BLUE       107U
#define REFEREE_SERVER_ID                 0x8080U

/** 比赛阶段（0x0001 的 game_progress） */
#define REFEREE_GAME_PROGRESS_NOT_STARTED    0U
#define REFEREE_GAME_PROGRESS_PREPARE        1U
#define REFEREE_GAME_PROGRESS_SELF_CHECK     2U
#define REFEREE_GAME_PROGRESS_COUNTDOWN      3U
#define REFEREE_GAME_PROGRESS_RUNNING        4U
#define REFEREE_GAME_PROGRESS_SETTLING       5U

/** 姿态（0x020D 的 sentry_info_2 bit 12-13） */
#define REFEREE_POSTURE_ATTACK      1U
#define REFEREE_POSTURE_DEFENCE     2U
#define REFEREE_POSTURE_MOVE        3U

/** 判罚等级（0x0104 的 level） */
#define REFEREE_WARNING_BOTH_YELLOW 1U
#define REFEREE_WARNING_YELLOW      2U
#define REFEREE_WARNING_RED         3U
#define REFEREE_WARNING_LOSE        4U

/* ============================ 解码结果结构体 ============================ */

/** 0x0001 比赛状态（11 B） */
typedef struct
{
    uint8_t  game_type;         /**< bit0-3 比赛类型 */
    uint8_t  game_progress;     /**< bit4-7 当前比赛阶段 */
    uint16_t stage_remain_time; /**< 当前阶段剩余秒数 */
    uint64_t sync_time_stamp;   /**< NTP 时间戳，未连上 NTP 时为 0 */
} referee_game_status_t;

/** 0x0002 比赛结果（1 B） */
typedef struct
{
    uint8_t winner;             /**< 0 平局 / 1 红胜 / 2 蓝胜 */
} referee_game_result_t;

/** 0x0003 机器人血量（24 B） */
typedef struct
{
    uint16_t heavy_engineer_hp; /**< 己方 1 号重装；未上场或被罚下为 0 */
    uint16_t standard_3_hp;     /**< 己方 3 号步兵 */
    uint16_t standard_4_hp;     /**< 己方 4 号步兵 */
    int16_t  total_damage_diff; /**< 己方全队总伤害 - 对方全队总伤害 */
    uint16_t sentry_hp;         /**< 己方 7 号哨兵 */
    uint16_t r_outpost_hp;      /**< R 前哨 */
    uint16_t base_hp;           /**< 己方基地 */
    uint16_t b_outpost_hp;      /**< B 前哨 */
    uint16_t enemy_base_hp;     /**< 对方基地 */
    uint16_t own_control;       /**< 己方累计控制度 */
    uint16_t enemy_control;     /**< 对方累计控制度 */
} referee_robot_hp_t;

/** 0x0104 裁判警告（3 B） */
typedef struct
{
    uint8_t level;              /**< 判罚等级，见 REFEREE_WARNING_* */
    uint8_t offending_robot_id; /**< 违规机器人 ID；判负/双方黄牌时为 0 */
    uint8_t count;              /**< 该等级违规次数 */
} referee_warning_t;

/** 0x0201 机器人性能（17 B） */
typedef struct
{
    uint8_t  robot_id;
    uint8_t  robot_level;
    uint16_t current_hp;
    uint16_t maximum_hp;
    uint16_t shooter_cooling_value; /**< 每秒热量冷却值 */
    uint16_t shooter_heat_limit;    /**< 热量上限 */
    uint16_t chassis_power_limit;   /**< 底盘功率上限 W */
    float    bullet_speed_limit;    /**< 射击初速度上限 m/s */
    bool     power_gimbal_on;       /**< 电源管理模块 gimbal 口是否 24 V 输出 */
    bool     power_chassis_on;      /**< chassis 口 */
    bool     power_shooter_on;      /**< shooter 口 */
} referee_robot_status_t;

/** 0x0202 功率与热量（14 B） */
typedef struct
{
    uint16_t buffer_energy;    /**< 缓冲能量 J */
    uint16_t heat_17mm;        /**< 17mm 当前热量 */
    uint16_t heat_42mm;        /**< 42mm 当前热量 */
} referee_power_heat_t;

/** 0x0203 机器人位置（12 B） */
typedef struct
{
    float x_m;      /**< 单位 m */
    float y_m;      /**< 单位 m */
    float yaw_deg;  /**< 朝向，度，正北为 0 */
} referee_robot_pos_t;

/** 0x0204 机器人增益（7 B） */
typedef struct
{
    uint8_t  recovery_buff;      /**< 回血增益，百分比（10 = 每秒回 10% 上限） */
    uint16_t cooling_buff;       /**< 热量冷却增益，直接值（x = 增加 x/s） */
    uint8_t  defence_buff;       /**< 防御增益，百分比 */
    uint8_t  vulnerability_buff; /**< 负防御增益，百分比（30 = -30%） */
    uint16_t attack_buff;        /**< 攻击增益，百分比 */
} referee_buff_t;

/** 0x0207 实时射击（7 B） */
typedef struct
{
    uint8_t bullet_type;        /**< 1: 17mm / 2: 42mm */
    uint8_t shooter_number;     /**< 1: 17mm 机构 / 3: 42mm 机构 */
    uint8_t launching_frequency;/**< 弹丸射速 Hz */
    float   initial_speed;      /**< 弹丸初速度 m/s */
} referee_shoot_t;

/** 0x0208 允许发弹量与金币（8 B） */
typedef struct
{
    uint16_t allowance_17mm;     /**< 自身 17mm 允许发弹量 */
    uint16_t allowance_42mm;     /**< 42mm 允许发弹量 */
    uint16_t remaining_gold_coin;/**< 剩余金币 */
    uint16_t fortress_allowance; /**< 堡垒增益点储备允许发弹量 */
} referee_allowance_t;

/** 0x020B 地面机器人位置（40 B，仅发给哨兵） */
typedef struct
{
    float heavy_engineer_x; /**< 己方 1 号重装，单位 m */
    float heavy_engineer_y;
    bool  heavy_engineer_valid;
    float standard_3_x;     /**< 己方 3 号步兵 */
    float standard_3_y;
    bool  standard_3_valid;
    float standard_4_x;     /**< 己方 4 号步兵 */
    float standard_4_y;
    bool  standard_4_valid;
} referee_ground_pos_t;

/** 0x020D 哨兵自主决策同步（14 B，仅发给哨兵） */
typedef struct
{
    /* --- sentry_info (u32, 字节 0-3) --- */
    uint16_t exchanged_allowance;      /**< bit0-10  已兑换的允许发弹量 */
    uint8_t  remote_allowance_count;   /**< bit11-14 远程兑换发弹量次数 */
    uint8_t  remote_hp_count;          /**< bit15-18 远程兑换血量次数 */
    bool     can_confirm_revive;       /**< bit19    当前可确认免费复活 */
    bool     can_buy_instant_revive;   /**< bit20    当前可兑换立即复活 */
    uint16_t instant_revive_cost;      /**< bit21-30 立即复活所需金币 */

    /* --- sentry_info_2 (u16, 字节 4-5) --- */
    bool     out_of_combat;            /**< bit0     是否脱战 */
    uint16_t team_allowance_remain;    /**< bit1-11  队伍 17mm 剩余可兑换数 */
    uint8_t  posture;                  /**< bit12-13 当前姿态 */
    bool     energy_rune_can_activate; /**< bit14    能量机关是否可激活 */
    bool     posture_enhanced;         /**< bit15    是否处于强化姿态 */

    /* --- sentry_info_3 (u64, 字节 6-13) --- */
    uint8_t attack_degrade_remain_s;   /**< bit0-7   进攻姿态弱化前剩余秒数 */
    uint8_t defence_degrade_remain_s;  /**< bit8-15  防御姿态弱化前剩余秒数 */
    uint8_t move_degrade_remain_s;     /**< bit16-23 移动姿态弱化前剩余秒数 */
    uint8_t attack_enhance_remain_s;   /**< bit32-39 强化进攻姿态剩余秒数 */
    uint8_t defence_enhance_remain_s;  /**< bit40-47 强化防御姿态剩余秒数 */
    uint8_t move_enhance_remain_s;     /**< bit48-55 强化移动姿态剩余秒数 */
} referee_sentry_info_t;

#ifdef __cplusplus
}
#endif

#endif /* MODULES_PROTOCOL_REFEREE_REGS_H */
