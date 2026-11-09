/**
  ******************************************************************************
  * @file    decode.c
  * @brief   裁判系统帧数据段 → 结构体
  *
  * @note    读字段统一走 rd_u8/rd_u16/rd_u32/rd_u64/rd_f32：
  *          它们内部用 memcpy 到对齐的局部变量再读，
  *          所以对奇数地址的 payload 也是安全的（Cortex-M4 的 VFP 不支持非对齐）。
  *          偏移量直接对着协议表格抄，便于以后逐条复核。
  ******************************************************************************
  */
#include "decode.h"

#include <stddef.h>
#include <string.h>

/* ------------------------- 小端、非对齐安全的读取 ------------------------- */

static uint8_t rd_u8(const uint8_t *p)
{
    return p[0];
}

static uint16_t rd_u16(const uint8_t *p)
{
    uint16_t v = 0U;
    (void)memcpy(&v, p, sizeof(v));
    return v;
}

static uint32_t rd_u32(const uint8_t *p)
{
    uint32_t v = 0U;
    (void)memcpy(&v, p, sizeof(v));
    return v;
}

static uint64_t rd_u64(const uint8_t *p)
{
    uint64_t v = 0U;
    (void)memcpy(&v, p, sizeof(v));
    return v;
}

static float rd_f32(const uint8_t *p)
{
    float v = 0.0f;
    (void)memcpy(&v, p, sizeof(v));
    return v;
}

#define NEED(p, n)  (((p) != NULL) && ((n) > 0U))

/* ------------------------------ 0x0001 ---------------------------------- */
bool referee_decode_game_status(const uint8_t *data, uint16_t len, referee_game_status_t *out)
{
    uint8_t b0;

    if (!NEED(data, len) || (out == NULL) || (len < REFEREE_LEN_GAME_STATUS))
    {
        return false;
    }

    b0 = rd_u8(&data[0]);
    out->game_type         = (uint8_t)(b0 & 0x0FU);
    out->game_progress     = (uint8_t)((b0 >> 4) & 0x0FU);
    out->stage_remain_time = rd_u16(&data[1]);
    out->sync_time_stamp   = rd_u64(&data[3]);

    return true;
}

/* ------------------------------ 0x0002 ---------------------------------- */
bool referee_decode_game_result(const uint8_t *data, uint16_t len, referee_game_result_t *out)
{
    if (!NEED(data, len) || (out == NULL) || (len < REFEREE_LEN_GAME_RESULT))
    {
        return false;
    }

    out->winner = rd_u8(&data[0]);
    return true;
}

/* ------------------------------ 0x0003 ---------------------------------- */
bool referee_decode_robot_hp(const uint8_t *data, uint16_t len, referee_robot_hp_t *out)
{
    if (!NEED(data, len) || (out == NULL) || (len < REFEREE_LEN_ROBOT_HP))
    {
        return false;
    }

    out->heavy_engineer_hp = rd_u16(&data[0]);   /* 2-3 保留 */
    out->standard_3_hp     = rd_u16(&data[4]);
    out->standard_4_hp     = rd_u16(&data[6]);
    out->total_damage_diff = (int16_t)rd_u16(&data[8]);
    out->sentry_hp         = rd_u16(&data[10]);
    out->r_outpost_hp      = rd_u16(&data[12]);
    out->base_hp           = rd_u16(&data[14]);
    out->b_outpost_hp      = rd_u16(&data[16]);
    out->enemy_base_hp     = rd_u16(&data[18]);
    out->own_control       = rd_u16(&data[20]);
    out->enemy_control     = rd_u16(&data[22]);

    return true;
}

/* ------------------------------ 0x0104 ---------------------------------- */
bool referee_decode_warning(const uint8_t *data, uint16_t len, referee_warning_t *out)
{
    if (!NEED(data, len) || (out == NULL) || (len < REFEREE_LEN_WARNING))
    {
        return false;
    }

    out->level              = rd_u8(&data[0]);
    out->offending_robot_id = rd_u8(&data[1]);
    out->count              = rd_u8(&data[2]);

    return true;
}

/* ------------------------------ 0x0201 ---------------------------------- */
bool referee_decode_robot_status(const uint8_t *data, uint16_t len, referee_robot_status_t *out)
{
    uint8_t pw;

    if (!NEED(data, len) || (out == NULL) || (len < REFEREE_LEN_ROBOT_STATUS))
    {
        return false;
    }

    out->robot_id              = rd_u8(&data[0]);
    out->robot_level           = rd_u8(&data[1]);
    out->current_hp            = rd_u16(&data[2]);
    out->maximum_hp            = rd_u16(&data[4]);
    out->shooter_cooling_value = rd_u16(&data[6]);
    out->shooter_heat_limit    = rd_u16(&data[8]);
    out->chassis_power_limit   = rd_u16(&data[10]);
    out->bullet_speed_limit    = rd_f32(&data[12]);

    pw = rd_u8(&data[16]);
    out->power_gimbal_on  = ((pw & 0x01U) != 0U);
    out->power_chassis_on = ((pw & 0x02U) != 0U);
    out->power_shooter_on = ((pw & 0x04U) != 0U);

    return true;
}

/* ------------------------------ 0x0202 ---------------------------------- */
bool referee_decode_power_heat(const uint8_t *data, uint16_t len, referee_power_heat_t *out)
{
    if (!NEED(data, len) || (out == NULL) || (len < REFEREE_LEN_POWER_HEAT))
    {
        return false;
    }

    /* 0-7 全为保留位（2027 协议 表 1-13，不再下发电压/电流/实际功率） */
    out->buffer_energy = rd_u16(&data[8]);
    out->heat_17mm     = rd_u16(&data[10]);
    out->heat_42mm     = rd_u16(&data[12]);

    return true;
}

/* ------------------------------ 0x0203 ---------------------------------- */
bool referee_decode_robot_pos(const uint8_t *data, uint16_t len, referee_robot_pos_t *out)
{
    if (!NEED(data, len) || (out == NULL) || (len < REFEREE_LEN_ROBOT_POS))
    {
        return false;
    }

    out->x_m     = rd_f32(&data[0]);
    out->y_m     = rd_f32(&data[4]);
    out->yaw_deg = rd_f32(&data[8]);

    return true;
}

/* ------------------------------ 0x0204 ---------------------------------- */
bool referee_decode_buff(const uint8_t *data, uint16_t len, referee_buff_t *out)
{
    if (!NEED(data, len) || (out == NULL) || (len < REFEREE_LEN_BUFF))
    {
        return false;
    }

    out->recovery_buff      = rd_u8(&data[0]);
    out->cooling_buff       = rd_u16(&data[1]);
    out->defence_buff       = rd_u8(&data[3]);
    out->vulnerability_buff = rd_u8(&data[4]);
    out->attack_buff        = rd_u16(&data[5]);

    return true;
}

/* ------------------------------ 0x0207 ---------------------------------- */
bool referee_decode_shoot(const uint8_t *data, uint16_t len, referee_shoot_t *out)
{
    if (!NEED(data, len) || (out == NULL) || (len < REFEREE_LEN_SHOOT))
    {
        return false;
    }

    out->bullet_type         = rd_u8(&data[0]);
    out->shooter_number      = rd_u8(&data[1]);
    out->launching_frequency = rd_u8(&data[2]);
    out->initial_speed       = rd_f32(&data[3]);

    return true;
}

/* ------------------------------ 0x0208 ---------------------------------- */
bool referee_decode_allowance(const uint8_t *data, uint16_t len, referee_allowance_t *out)
{
    if (!NEED(data, len) || (out == NULL) || (len < REFEREE_LEN_ALLOWANCE))
    {
        return false;
    }

    out->allowance_17mm      = rd_u16(&data[0]);
    out->allowance_42mm      = rd_u16(&data[2]);
    out->remaining_gold_coin = rd_u16(&data[4]);
    out->fortress_allowance  = rd_u16(&data[6]);

    return true;
}

/* ------------------------------ 0x020B ---------------------------------- */
bool referee_decode_ground_pos(const uint8_t *data, uint16_t len, referee_ground_pos_t *out)
{
    /* 保留位里的坐标视为无效；用 !(x==0 && y==0) 判断过于宽松，
     * 这里只做「保留位全 0」的弱判断，具体可信度交给决策层。 */
    uint32_t res0;
    uint32_t res1;

    if (!NEED(data, len) || (out == NULL) || (len < REFEREE_LEN_GROUND_POS))
    {
        return false;
    }

    out->heavy_engineer_x = rd_f32(&data[0]);
    out->heavy_engineer_y = rd_f32(&data[4]);

    res0 = rd_u32(&data[8]);
    res1 = rd_u32(&data[12]);
    out->heavy_engineer_valid = ((res0 != 0U) && (res1 != 0U)) ? false : true;

    out->standard_3_x = rd_f32(&data[16]);
    out->standard_3_y = rd_f32(&data[20]);
    out->standard_3_valid = true;

    out->standard_4_x = rd_f32(&data[24]);
    out->standard_4_y = rd_f32(&data[28]);
    out->standard_4_valid = true;

    return true;
}

/* ------------------------------ 0x020D ---------------------------------- */
bool referee_decode_sentry_info(const uint8_t *data, uint16_t len, referee_sentry_info_t *out)
{
    uint32_t info1;
    uint16_t info2;
    uint64_t info3;

    if (!NEED(data, len) || (out == NULL) || (len < REFEREE_LEN_SENTRY_INFO))
    {
        return false;
    }

    info1 = rd_u32(&data[0]);
    info2 = rd_u16(&data[4]);
    info3 = rd_u64(&data[6]);

    /* --- sentry_info ------------------------------------------------- */
    out->exchanged_allowance    = (uint16_t)(info1 & 0x7FFU);            /* bit 0-10  */
    out->remote_allowance_count = (uint8_t)((info1 >> 11) & 0x0FU);      /* bit 11-14 */
    out->remote_hp_count        = (uint8_t)((info1 >> 15) & 0x0FU);      /* bit 15-18 */
    out->can_confirm_revive     = ((info1 >> 19) & 0x01U) != 0U;         /* bit 19    */
    out->can_buy_instant_revive = ((info1 >> 20) & 0x01U) != 0U;         /* bit 20    */
    out->instant_revive_cost    = (uint16_t)((info1 >> 21) & 0x3FFU);    /* bit 21-30 */

    /* --- sentry_info_2 ----------------------------------------------- */
    out->out_of_combat            = (info2 & 0x0001U) != 0U;             /* bit 0     */
    out->team_allowance_remain    = (uint16_t)((info2 >> 1) & 0x7FFU);   /* bit 1-11  */
    out->posture                  = (uint8_t)((info2 >> 12) & 0x03U);    /* bit 12-13 */
    out->energy_rune_can_activate = ((info2 >> 14) & 0x01U) != 0U;       /* bit 14    */
    out->posture_enhanced         = ((info2 >> 15) & 0x01U) != 0U;       /* bit 15    */

    /* --- sentry_info_3 ----------------------------------------------- */
    out->attack_degrade_remain_s  = (uint8_t)(info3 & 0xFFU);            /* bit 0-7   */
    out->defence_degrade_remain_s = (uint8_t)((info3 >> 8) & 0xFFU);     /* bit 8-15  */
    out->move_degrade_remain_s    = (uint8_t)((info3 >> 16) & 0xFFU);    /* bit 16-23 */
    out->attack_enhance_remain_s  = (uint8_t)((info3 >> 32) & 0xFFU);    /* bit 32-39 */
    out->defence_enhance_remain_s = (uint8_t)((info3 >> 40) & 0xFFU);    /* bit 40-47 */
    out->move_enhance_remain_s    = (uint8_t)((info3 >> 48) & 0xFFU);    /* bit 48-55 */

    return true;
}
