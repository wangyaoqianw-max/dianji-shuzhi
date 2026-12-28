/******************************************************************************
 * Copyright (c) 2026 项目作者
 * @file platform_fdcan_g431.c
 * @brief 将标准无 BRS 的 CAN FD 接入 STM32G431 FDCAN1。
 * @author 项目开发组
 * @date 2026-12-26
 * @version 0.1.0
 ******************************************************************************/

/* ============================ 头文件依赖 ============================ */

#include "platform_fdcan.h"

#include "fdcan.h"

/* ============================ 内部常量 ============================== */

static const uint8_t FDCAN_DLC_BYTES[] = {
    0U, 1U, 2U, 3U, 4U, 5U, 6U, 7U, 8U, 12U, 16U, 20U, 24U, 32U, 48U, 64U
};

/* ============================ 对外接口 ============================== */

bool platform_fdcan_start(uint16_t rxId)
{
    if (rxId > 0x7FFU) {
        return false;
    }

    const FDCAN_FilterTypeDef filter = {
        .IdType = FDCAN_STANDARD_ID,
        .FilterIndex = 0U,
        .FilterType = FDCAN_FILTER_MASK,
        .FilterConfig = FDCAN_FILTER_TO_RXFIFO0,
        .FilterID1 = rxId,
        .FilterID2 = 0x7FFU,
    };

    return HAL_FDCAN_ConfigFilter(&hfdcan1, &filter) == HAL_OK &&
           HAL_FDCAN_ConfigGlobalFilter(&hfdcan1, FDCAN_REJECT, FDCAN_REJECT,
                                        FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE) == HAL_OK &&
           HAL_FDCAN_Start(&hfdcan1) == HAL_OK;
}

bool platform_fdcan_can_send(void)
{
    return HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan1) != 0U;
}

bool platform_fdcan_receive(platform_fdcan_frame_t *frame)
{
    FDCAN_RxHeaderTypeDef header;

    if (HAL_FDCAN_GetRxFifoFillLevel(&hfdcan1, FDCAN_RX_FIFO0) == 0U ||
        HAL_FDCAN_GetRxMessage(&hfdcan1, FDCAN_RX_FIFO0, &header, frame->data) != HAL_OK ||
        header.FDFormat != FDCAN_FD_CAN || header.BitRateSwitch != FDCAN_BRS_OFF) {
        return false;
    }

    frame->id = (uint16_t)header.Identifier;
    frame->length = FDCAN_DLC_BYTES[header.DataLength];
    return true;
}

bool platform_fdcan_send(const platform_fdcan_frame_t *frame)
{
    uint32_t dlc = 0U;
    while (dlc < sizeof(FDCAN_DLC_BYTES) && FDCAN_DLC_BYTES[dlc] != frame->length) {
        ++dlc;
    }
    if (frame->id > 0x7FFU || dlc == sizeof(FDCAN_DLC_BYTES)) {
        return false;
    }

    const FDCAN_TxHeaderTypeDef header = {
        .Identifier = frame->id,
        .IdType = FDCAN_STANDARD_ID,
        .TxFrameType = FDCAN_DATA_FRAME,
        .DataLength = dlc,
        .ErrorStateIndicator = FDCAN_ESI_ACTIVE,
        .BitRateSwitch = FDCAN_BRS_OFF,
        .FDFormat = FDCAN_FD_CAN,
        .TxEventFifoControl = FDCAN_NO_TX_EVENTS,
    };

    return HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &header, frame->data) == HAL_OK;
}
