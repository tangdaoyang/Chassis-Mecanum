/* FDCAN port of USTC-RoboWalker CAN driver (yssickjgd, (c) 2022).
 * C11, Classic CAN standard data frames, explicit status returns. */
#include "drv_can.h"
Struct_CAN_Manage_Object CAN1_Manage_Object = {0};
Struct_CAN_Manage_Object CAN2_Manage_Object = {0};
Struct_CAN_Manage_Object CAN3_Manage_Object = {0};
static Struct_CAN_Manage_Object *CAN_Object(FDCAN_HandleTypeDef *hcan)
{
    if (hcan == NULL) return NULL;
    if (hcan->Instance == FDCAN1) return &CAN1_Manage_Object;
    if (hcan->Instance == FDCAN2) return &CAN2_Manage_Object;
    if (hcan->Instance == FDCAN3) return &CAN3_Manage_Object;
    return NULL;
}
HAL_StatusTypeDef CAN_Init(FDCAN_HandleTypeDef *hcan, CAN_Call_Back callback)
{
    Struct_CAN_Manage_Object *object = CAN_Object(hcan);
    HAL_StatusTypeDef status;
    if (object == NULL || hcan->Init.FrameFormat != FDCAN_FRAME_CLASSIC ||
        hcan->Init.TxFifoQueueElmtsNbr == 0U) return HAL_ERROR;
    if (callback != NULL && hcan->Init.RxFifo0ElmtsNbr == 0U) return HAL_ERROR;
    /* Ignore feedback in send-only mode; reject remote and extended frames.
     * Optional polling mode accepts standard data frames into FIFO0. */
    status = HAL_FDCAN_ConfigGlobalFilter(hcan,
        callback == NULL ? FDCAN_REJECT : FDCAN_ACCEPT_IN_RX_FIFO0,
        FDCAN_REJECT, FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE);
    if (status != HAL_OK) return status;
    status = HAL_FDCAN_Start(hcan);
    if (status != HAL_OK) return status;
    const uint32_t start_tick = HAL_GetTick();
    while ((hcan->Instance->CCCR & FDCAN_CCCR_INIT) != 0U)
    {
        if (HAL_GetTick() - start_tick >= 10U) return HAL_TIMEOUT;
    }
    object->CAN_Handler = hcan;
    object->Callback_Function = callback;
    return HAL_OK;
}
HAL_StatusTypeDef CAN_Send_Data(FDCAN_HandleTypeDef *hcan, uint16_t id,
                               uint8_t *data, uint16_t length)
{
    FDCAN_TxHeaderTypeDef header = {0};
    uint8_t empty = 0U;
    static const uint32_t dlc[9] = {
        FDCAN_DLC_BYTES_0, FDCAN_DLC_BYTES_1, FDCAN_DLC_BYTES_2,
        FDCAN_DLC_BYTES_3, FDCAN_DLC_BYTES_4, FDCAN_DLC_BYTES_5,
        FDCAN_DLC_BYTES_6, FDCAN_DLC_BYTES_7, FDCAN_DLC_BYTES_8
    };
    if (CAN_Object(hcan) == NULL || id > 0x7FFU || length > 8U ||
        (data == NULL && length != 0U)) return HAL_ERROR;
    if (hcan->State != HAL_FDCAN_STATE_BUSY) return HAL_ERROR;
    if (HAL_FDCAN_GetTxFifoFreeLevel(hcan) == 0U) return HAL_BUSY;
    header.Identifier = id;
    header.IdType = FDCAN_STANDARD_ID;
    header.TxFrameType = FDCAN_DATA_FRAME;
    header.DataLength = dlc[length];
    header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    header.BitRateSwitch = FDCAN_BRS_OFF;
    header.FDFormat = FDCAN_CLASSIC_CAN;
    header.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    header.MessageMarker = 0U;
    /* HAL_OK means queued, not confirmed execution by the motor. */
    return HAL_FDCAN_AddMessageToTxFifoQ(hcan, &header,
                                        data == NULL ? &empty : data);
}
HAL_StatusTypeDef can_filter_mask_config(FDCAN_HandleTypeDef *hcan,
    uint8_t object_para, uint32_t id, uint32_t mask)
{
    FDCAN_FilterTypeDef filter = {0};
    uint32_t fifo = (object_para >> 2U) & 1U;
    if (CAN_Object(hcan) == NULL || (object_para & 3U) != 0U ||
        id > 0x7FFU || mask > 0x7FFU) return HAL_ERROR;
    /* Each FDCAN has its own filter indexes, starting at 0 (not 14). */
    filter.FilterIndex = object_para >> 3U;
    if (filter.FilterIndex >= hcan->Init.StdFiltersNbr) return HAL_ERROR;
    if ((!fifo && !hcan->Init.RxFifo0ElmtsNbr) ||
        (fifo && !hcan->Init.RxFifo1ElmtsNbr)) return HAL_ERROR;
    filter.IdType = FDCAN_STANDARD_ID;
    filter.FilterType = FDCAN_FILTER_MASK;
    filter.FilterConfig = fifo ? FDCAN_FILTER_TO_RXFIFO1 : FDCAN_FILTER_TO_RXFIFO0;
    filter.FilterID1 = id;
    filter.FilterID2 = mask;
    return HAL_FDCAN_ConfigFilter(hcan, &filter);
}
HAL_StatusTypeDef CAN_Poll(FDCAN_HandleTypeDef *hcan)
{
    Struct_CAN_Manage_Object *object = CAN_Object(hcan);
    if (object == NULL || object->Callback_Function == NULL) return HAL_ERROR;
    for (uint32_t fifo = 0U; fifo < 2U; ++fifo) {
        uint32_t location = fifo ? FDCAN_RX_FIFO1 : FDCAN_RX_FIFO0;
        for (uint32_t n = 0U; n < 8U; ++n) {
            if (HAL_FDCAN_GetRxFifoFillLevel(hcan, location) == 0U) break;
            HAL_StatusTypeDef status = HAL_FDCAN_GetRxMessage(hcan, location,
                &object->Rx_Buffer.Header, object->Rx_Buffer.Data);
            if (status != HAL_OK) return status;
            if (object->Rx_Buffer.Header.FDFormat == FDCAN_CLASSIC_CAN &&
                object->Rx_Buffer.Header.RxFrameType == FDCAN_DATA_FRAME)
                object->Callback_Function(&object->Rx_Buffer);
        }
    }
    return HAL_OK;
}
