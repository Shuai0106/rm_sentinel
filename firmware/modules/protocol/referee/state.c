/**
  ******************************************************************************
  * @file    state.c
  * @brief   裁判系统权威快照 + 链路看门狗 + 边沿事件
  ******************************************************************************
  */
#include "state.h"

#include "decode.h"

#include <stddef.h>
#include <string.h>

void referee_state_init(referee_state_t *st, uint32_t now_ms)
{
    if (st == NULL)
    {
        return;
    }

    (void)memset(st, 0, sizeof(*st));

    st->last_status_ms = now_ms;
    st->link_ok        = false;
    st->link_primed    = false;
}

bool referee_state_link_ok(const referee_state_t *st)
{
    return (st != NULL) && (st->link_ok);
}

const referee_state_t *referee_state_snapshot(const referee_state_t *st)
{
    return st;
}

/* 热量是否已达上限。需要 0x0201（上限）与 0x0202（当前热量）都到过 */
static bool heat_is_over(const referee_state_t *st)
{
    if ((!st->primed_status) || (!st->primed_power))
    {
        return false;
    }

    if (st->status.shooter_heat_limit == 0U)
    {
        return false;
    }

    return (st->power.heat_17mm >= st->status.shooter_heat_limit);
}

/* 温度类事件：两个来源都会影响，统一在一个地方算 */
static uint32_t update_heat_edge(referee_state_t *st)
{
    uint32_t ev = 0U;
    bool now_over;

    if ((!st->primed_status) || (!st->primed_power))
    {
        return 0U;
    }

    now_over = heat_is_over(st);

    if (now_over != st->prev_heat_over)
    {
        ev |= now_over ? REF_EV_HEAT_OVER : REF_EV_HEAT_CLEAR;
        st->prev_heat_over = now_over;
    }

    return ev;
}

uint32_t referee_state_on_frame(referee_state_t *st, const frame_t *f, uint32_t now_ms)
{
    uint32_t ev = 0U;

    if ((st == NULL) || (f == NULL))
    {
        return 0U;
    }

    st->frame_count++;

    switch (f->cmd_id)
    {
        /* ---------------------------- 比赛状态 --------------------------- */
        case REFEREE_CMD_GAME_STATUS:
        {
            if (!referee_decode_game_status(f->data, f->len, &st->game))
            {
                st->decode_error++;
                break;
            }

            if (st->primed_game)
            {
                bool was_running = (st->prev_game_progress == REFEREE_GAME_PROGRESS_RUNNING);
                bool is_running  = (st->game.game_progress == REFEREE_GAME_PROGRESS_RUNNING);

                if ((!was_running) && is_running)
                {
                    ev |= REF_EV_GAME_START;
                }
                else if (was_running && (!is_running))
                {
                    ev |= REF_EV_GAME_END;
                }
            }

            st->prev_game_progress = st->game.game_progress;
            st->primed_game        = true;
            break;
        }

        /* ---------------------------- 机器人血量 ------------------------- */
        case REFEREE_CMD_ROBOT_HP:
        {
            if (!referee_decode_robot_hp(f->data, f->len, &st->hp))
            {
                st->decode_error++;
            }
            break;
        }

        /* ---------------------------- 判罚警告 --------------------------- */
        case REFEREE_CMD_WARNING:
        {
            if (!referee_decode_warning(f->data, f->len, &st->warning))
            {
                st->decode_error++;
            }
            break;
        }

        /* ---------------------------- 机器人性能 ------------------------- */
        case REFEREE_CMD_ROBOT_STATUS:
        {
            bool was_power_chassis;
            uint16_t prev_hp;

            if (!referee_decode_robot_status(f->data, f->len, &st->status))
            {
                st->decode_error++;
                break;
            }

            /* --- 链路：收到 0x0201 就算通 --- */
            st->last_status_ms = now_ms;

            if (!st->link_ok)
            {
                st->link_ok = true;
                /* 首次接通不报 LINK_OK，避免上电瞬间一堆假事件 */
                if (st->link_primed)
                {
                    ev |= REF_EV_LINK_OK;
                }
            }
            st->link_primed = true;

            /* --- 电源 / 血量 边沿 --- */
            if (st->primed_status)
            {
                was_power_chassis = st->prev_power_chassis_on;
                prev_hp           = st->prev_hp;

                if (was_power_chassis && (!st->status.power_chassis_on))
                {
                    ev |= REF_EV_POWER_CUTOFF;
                }
                else if ((!was_power_chassis) && st->status.power_chassis_on)
                {
                    ev |= REF_EV_POWER_RESTORED;
                }

                if ((prev_hp > 0U) && (st->status.current_hp == 0U))
                {
                    ev |= REF_EV_HP_ZERO;
                }
            }

            st->prev_power_chassis_on = st->status.power_chassis_on;
            st->prev_hp               = st->status.current_hp;
            st->primed_status         = true;

            /* 热量上限可能在这一帧变化，重算一次 */
            ev |= update_heat_edge(st);
            break;
        }

        /* ---------------------------- 功率与热量 ------------------------- */
        case REFEREE_CMD_POWER_HEAT:
        {
            if (!referee_decode_power_heat(f->data, f->len, &st->power))
            {
                st->decode_error++;
                break;
            }

            st->primed_power = true;
            ev |= update_heat_edge(st);
            break;
        }

        /* ---------------------------- 位置 ------------------------------- */
        case REFEREE_CMD_ROBOT_POS:
        {
            if (!referee_decode_robot_pos(f->data, f->len, &st->pos))
            {
                st->decode_error++;
            }
            break;
        }

        /* ---------------------------- 增益 ------------------------------- */
        case REFEREE_CMD_BUFF:
        {
            if (!referee_decode_buff(f->data, f->len, &st->buff))
            {
                st->decode_error++;
            }
            break;
        }

        /* ---------------------------- 射击 ------------------------------- */
        case REFEREE_CMD_SHOOT:
        {
            /* 射击信息只做透传，不产生事件（弹速标定用） */
            referee_shoot_t tmp;
            if (!referee_decode_shoot(f->data, f->len, &tmp))
            {
                st->decode_error++;
            }
            break;
        }

        /* ---------------------------- 弹量与金币 ------------------------- */
        case REFEREE_CMD_ALLOWANCE:
        {
            if (!referee_decode_allowance(f->data, f->len, &st->allowance))
            {
                st->decode_error++;
            }
            break;
        }

        /* ---------------------------- 队友位置 --------------------------- */
        case REFEREE_CMD_GROUND_POS:
        {
            if (!referee_decode_ground_pos(f->data, f->len, &st->ground))
            {
                st->decode_error++;
            }
            break;
        }

        /* ---------------------------- 哨兵自主决策 ----------------------- */
        case REFEREE_CMD_SENTRY_INFO:
        {
            if (!referee_decode_sentry_info(f->data, f->len, &st->sentry))
            {
                st->decode_error++;
                break;
            }

            if (st->primed_sentry)
            {
                bool was_ready = st->prev_revive_ready;
                bool is_ready  = st->sentry.can_confirm_revive;

                if ((!was_ready) && is_ready)
                {
                    ev |= REF_EV_REVIVE_READY;
                }
            }

            st->prev_revive_ready = st->sentry.can_confirm_revive;
            st->primed_sentry     = true;
            break;
        }

        default:
            st->unknown_cmd++;
            break;
    }

    return ev;
}

uint32_t referee_state_tick(referee_state_t *st, uint32_t now_ms)
{
    uint32_t ev = 0U;

    if (st == NULL)
    {
        return 0U;
    }

    /* 从未收到过 0x0201：链路本来就不可用，不产生事件 */
    if (!st->link_primed)
    {
        return 0U;
    }

    if (!st->link_ok)
    {
        return 0U;
    }

    /* 无符号相减，天然处理回绕 */
    if ((now_ms - st->last_status_ms) > REFEREE_LINK_TIMEOUT_MS)
    {
        st->link_ok = false;
        ev |= REF_EV_LINK_LOST;
    }

    return ev;
}
