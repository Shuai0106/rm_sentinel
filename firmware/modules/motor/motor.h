/**
  ******************************************************************************
  * @file    motor.h
  * @brief   电机统一接口
  *
  * 职责
  *   把「达妙 / 大疆 / 大然」这些厂商差异挡在驱动层之内，
  *   让控制层只面对一套单位、一套符号、一套调用方式。
  *
  * 对外接口
  *   motor_init_defaults()  填一个电机的静态配置
  *   motor_set()            下发目标（单位由 mode 决定）
  *   motor_update()         周期调用，做链路超时检测
  *
  * 依赖
  *   无。纯数据结构 + 函数指针，可在 PC 上测试。
  *
  * 为什么要有这一层
  *   控制层（pid / dual_yaw / ballistics）不应该知道
  *   「大 YAW 是达妙还是大疆」。否则换一个电机就要改控制代码。
  *
  * 单位约定（全部用输出轴，不用转子侧）
  *   pos_rad      弧度
  *   vel_rad_s    弧度/秒
  *   torque_nm    牛·米
  *   current_a    安培
  *   temp_c       摄氏度
  *
  * 符号约定
  *   dir = +1 表示电机正转时输出轴角度增加；= -1 表示反过来。
  *   驱动层必须把 dir 应用掉，上层永远看到「正目标 -> 角度增加」。
  ******************************************************************************
  */
#ifndef MODULES_MOTOR_MOTOR_H
#define MODULES_MOTOR_MOTOR_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 前置声明。
 * 必须放在 motor_ops_t 之前：如果在函数参数表里直接写 struct motor *，
 * C 会认为那是一个只在参数表内可见的新标签，与后面的定义不是同一个类型，
 * 表现为一堆 "incompatible pointer type"。 */
typedef struct motor motor_t;

/**
 * @brief 电机型号
 */
typedef enum
{
    MOTOR_KIND_UNKNOWN = 0,
    MOTOR_KIND_DM4310,      /**< 达妙 4310，MIT 模式 */
    MOTOR_KIND_GM6020,      /**< 大疆 GM6020，电压控制 */
    MOTOR_KIND_M3508,       /**< 大疆 M3508 + C620，电流控制 */
    MOTOR_KIND_M2006,       /**< 大疆 M2006 + C610，电流控制 */
    MOTOR_KIND_DR_PD01,     /**< 大然 PD-01-45D，参数化指令 */
} motor_kind_t;

/**
 * @brief 控制模式
 */
typedef enum
{
    MOTOR_MODE_OFF = 0,
    MOTOR_MODE_CURRENT,     /**< 目标为电流，单位 A（M3508 / M2006） */
    MOTOR_MODE_VOLTAGE,     /**< 目标为电压，单位 V（GM6020） */
    MOTOR_MODE_VELOCITY,    /**< 目标为角速度，单位 rad/s */
    MOTOR_MODE_POSITION,    /**< 目标为角度，单位 rad（大然） */
    MOTOR_MODE_MIT,         /**< 达妙 MIT：目标为角度，内部按 kp/kd 出力 */
} motor_mode_t;

/**
 * @brief 电机状态（上层只读）
 */
typedef struct
{
    float    pos_rad;       /**< 输出轴角度 */
    float    vel_rad_s;     /**< 输出轴角速度 */
    float    torque_nm;     /**< 输出轴力矩 */
    float    current_a;     /**< 电流 */
    float    temp_c;        /**< 温度 */
    uint8_t  error_code;    /**< 驱动器错误码（不同厂商含义不同） */

    int32_t  raw_pos;       /**< 原始编码器值，仅调试用 */
    uint32_t last_rx_ms;    /**< 最近一次收到反馈的时刻 */
    uint32_t rx_count;      /**< 收到的反馈帧数 */
    uint32_t rx_err;        /**< 解析失败的帧数 */

    bool     primed;        /**< 是否至少收到过一帧 */
    bool     online;        /**< 链路是否正常（由 motor_update 维护） */
    bool     angle_init;    /**< 多圈累积是否已初始化（首次反馈时置位） */
} motor_state_t;

/**
 * @brief 驱动操作集
 */
typedef struct
{
    /** 初始化硬件相关的东西（可选） */
    bool (*init)(motor_t *m);

    /** 下发目标；target 的单位由 mode 决定 */
    bool (*set_output)(motor_t *m, float target);

    /** 使能/失能（可选，没有就填 NULL） */
    bool (*enable)(motor_t *m, bool on);

    /** 收到反馈帧后解析；由 motor_mgr 调用 */
    void (*on_feedback)(motor_t *m, const uint8_t *data, uint8_t len, uint32_t now_ms);
} motor_ops_t;

/**
 * @brief 电机实例
 */
struct motor
{
    const char        *name;
    motor_kind_t       kind;
    motor_mode_t       mode;

    uint8_t            can_bus;
    uint16_t           ctrl_id;     /**< 控制帧 ID */
    uint16_t           fb_id;       /**< 反馈帧 ID */

    float              gear_ratio;  /**< 减速比：输出轴 = 转子 / gear_ratio */
    float              dir;         /**< +1 / -1 */
    float              limit_min;
    float              limit_max;

    uint32_t           timeout_ms;  /**< 多久没反馈算掉线 */
    const motor_ops_t *ops;

    float              cmd;         /**< 最近一次下发的目标（已限幅），供驱动打包时读取 */
    float              dr_ff_speed_rpm; /**< 大然 position feedforward speed (mode2), 0=mode0 */

    /* MIT 模式附加量（由 motor_set_mit 写入，驱动打包时读取） */
    float              mit_vel_rad_s;
    float              mit_kp;
    float              mit_kd;
    float              mit_torque_nm;

    motor_state_t      state;
};

/**
 * @brief 填充一个电机的静态配置
 * @note  ops 由各驱动自己赋值，这里不碰
 */
void motor_init_defaults(motor_t *m, const char *name, motor_kind_t kind,
                         uint8_t can_bus, uint16_t ctrl_id, uint16_t fb_id,
                         float gear_ratio, float dir);

/**
 * @brief 下发目标（会先按 limit_min/limit_max 限幅）
 * @return false 表示参数非法或驱动未就绪
 */
bool motor_set(motor_t *m, float target);

/**
 * @brief MIT 模式下发（目标 + 速度/刚度/阻尼/前馈力矩）
 * @note  pos 会被 limit_min/limit_max 限幅；kp/kd 不允许为负
 * @return false 表示参数非法、模式不是 MIT、或驱动未就绪
 */
bool motor_set_mit(motor_t *m, float pos, float vel, float kp, float kd, float torque);

/**
 * @brief 使能/失能（驱动不支持时返回 false）
 */
bool motor_enable(motor_t *m, bool on);

/**
 * @brief 周期调用：维护 online 标志
 * @note  未收到过任何反馈（primed == false）时不会被判为掉线，
 *        避免上电初期误报。
 */
void motor_update(motor_t *m, uint32_t now_ms);

/**
 * @brief 清空状态（复位时用）
 */
void motor_reset_state(motor_t *m);

#ifdef __cplusplus
}
#endif

#endif /* MODULES_MOTOR_MOTOR_H */
