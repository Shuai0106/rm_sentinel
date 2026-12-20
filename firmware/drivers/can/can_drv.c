/**
  ******************************************************************************
  * @file    can_drv.c
  * @brief   CAN1/CAN2 收发驱动（基于 STM32 HAL）
  ******************************************************************************
  */
#include "can_drv.h"

#include "can.h"

#include <stddef.h>
#include <string.h>

/* 过滤器 bank 分配：CAN1 用 0，CAN2 从 14 开始 */
#define CAN1_FILTER_BANK        0U
#define CAN2_FILTER_BANK        14U
#define CAN2_START_FILTER_BANK  14U

typedef struct
{
    uint8_t  bus;
    uint16_t id;
    uint8_t  len;
    uint8_t  data[8];
} can_rx_item_t;

static can_rx_item_t s_rx_queue[CAN_DRV_RX_QUEUE_SIZE];
static volatile uint16_t s_rx_head = 0U;
static volatile uint16_t s_rx_tail = 0U;
static volatile uint32_t s_rx_drop = 0U;

static CAN_HandleTypeDef *can_handle_of(uint8_t bus)
{
    if (bus == 1U)
    {
        return &hcan1;
    }
    if (bus == 2U)
    {
        return &hcan2;
    }
    return NULL;
}

static bool can_configure_filter(CAN_HandleTypeDef *hcan, uint32_t bank)
{
    CAN_FilterTypeDef filter;

    (void)memset(&filter, 0, sizeof(filter));

    filter.FilterBank           = bank;
    filter.FilterMode           = CAN_FILTERMODE_IDMASK;
    filter.FilterScale          = CAN_FILTERSCALE_32BIT;
    filter.FilterIdHigh         = 0U;
    filter.FilterIdLow          = 0U;
    filter.FilterMaskIdHigh     = 0U;
    filter.FilterMaskIdLow      = 0U;
    filter.FilterFIFOAssignment = CAN_RX_FIFO0;
    filter.FilterActivation     = ENABLE;
    filter.SlaveStartFilterBank = CAN2_START_FILTER_BANK;

    return (HAL_CAN_ConfigFilter(hcan, &filter) == HAL_OK);
}

bool can_drv_init(void)
{
    /* 先配置 CAN1（同时设定 CAN2 起始 bank），再配置 CAN2 */
    if (!can_configure_filter(&hcan1, CAN1_FILTER_BANK))
    {
        return false;
    }
    if (!can_configure_filter(&hcan2, CAN2_FILTER_BANK))
    {
        return false;
    }

    if (HAL_CAN_Start(&hcan1) != HAL_OK)
    {
        return false;
    }
    if (HAL_CAN_Start(&hcan2) != HAL_OK)
    {
        return false;
    }

    if (HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING) != HAL_OK)
    {
        return false;
    }
    if (HAL_CAN_ActivateNotification(&hcan2, CAN_IT_RX_FIFO0_MSG_PENDING) != HAL_OK)
    {
        return false;
    }

    s_rx_head = 0U;
    s_rx_tail = 0U;
    s_rx_drop = 0U;

    return true;
}

bool can_drv_tx(uint8_t bus, uint16_t std_id,
                const uint8_t *data, uint8_t len)
{
    CAN_HandleTypeDef *hcan = can_handle_of(bus);
    CAN_TxHeaderTypeDef hdr;
    uint32_t mailbox = 0U;

    if ((hcan == NULL) || (data == NULL) || (len > 8U) ||
        (std_id > 0x7FFU))
    {
        return false;
    }

    if (HAL_CAN_GetTxMailboxesFreeLevel(hcan) == 0U)
    {
        return false;
    }

    (void)memset(&hdr, 0, sizeof(hdr));

    hdr.StdId             = std_id;
    hdr.ExtId             = 0U;
    hdr.IDE               = CAN_ID_STD;
    hdr.RTR               = CAN_RTR_DATA;
    hdr.DLC               = len;
    hdr.TransmitGlobalTime = DISABLE;

    return (HAL_CAN_AddTxMessage(hcan, &hdr, (uint8_t *)data, &mailbox) == HAL_OK);
}

static void can_rx_push(uint8_t bus, const CAN_RxHeaderTypeDef *hdr,
                        const uint8_t *data)
{
    uint16_t next;
    uint8_t  len;

    next = (uint16_t)((s_rx_head + 1U) &
                      (uint16_t)(CAN_DRV_RX_QUEUE_SIZE - 1U));

    if (next == s_rx_tail)
    {
        s_rx_drop++;
        return;
    }

    len = (uint8_t)hdr->DLC;
    if (len > 8U)
    {
        len = 8U;
    }

    s_rx_queue[s_rx_head].bus  = bus;
    s_rx_queue[s_rx_head].id   = (uint16_t)hdr->StdId;
    s_rx_queue[s_rx_head].len  = len;

    if (len > 0U)
    {
        (void)memcpy(s_rx_queue[s_rx_head].data, data, len);
    }

    s_rx_head = next;
}

bool can_drv_receive(can_rx_frame_t *out)
{
    uint16_t next;

    if (out == NULL)
    {
        return false;
    }

    if (s_rx_tail == s_rx_head)
    {
        return false;
    }

    out->bus = s_rx_queue[s_rx_tail].bus;
    out->id  = s_rx_queue[s_rx_tail].id;
    out->len = s_rx_queue[s_rx_tail].len;

    if (out->len > 0U)
    {
        (void)memcpy(out->data, s_rx_queue[s_rx_tail].data, out->len);
    }

    next = (uint16_t)((s_rx_tail + 1U) &
                      (uint16_t)(CAN_DRV_RX_QUEUE_SIZE - 1U));
    s_rx_tail = next;

    return true;
}

uint32_t can_drv_rx_drop_count(void)
{
    return s_rx_drop;
}

/* ==========================================================================
 *  HAL CAN 回调
 * ========================================================================== */

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    CAN_RxHeaderTypeDef hdr;
    uint8_t data[8];
    uint8_t bus;

    if (hcan == NULL)
    {
        return;
    }

    if (hcan->Instance == CAN1)
    {
        bus = 1U;
    }
    else if (hcan->Instance == CAN2)
    {
        bus = 2U;
    }
    else
    {
        return;
    }

    while (HAL_CAN_GetRxFifoFillLevel(hcan, CAN_RX_FIFO0) > 0U)
    {
        if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &hdr, data) != HAL_OK)
        {
            break;
        }

        if ((hdr.IDE != CAN_ID_STD) || (hdr.RTR != CAN_RTR_DATA))
        {
            continue;
        }

        can_rx_push(bus, &hdr, data);
    }
}
