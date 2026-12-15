#ifndef DRV_CAN_H
#define DRV_CAN_H
#include "fdcan.h"
#include <stddef.h>
#ifdef __cplusplus
extern "C" {
#endif
#define CAN_FILTER(x) ((uint8_t)((x) << 3U))
#define CAN_FIFO_0 (0U << 2U)
#define CAN_FIFO_1 (1U << 2U)
#define CAN_STDID (0U << 1U)
#define CAN_EXTID (1U << 1U)
#define CAN_DATA_TYPE 0U
#define CAN_REMOTE_TYPE 1U
typedef struct Struct_CAN_Rx_Buffer {
    FDCAN_RxHeaderTypeDef Header;
    uint8_t Data[8];
} Struct_CAN_Rx_Buffer;
typedef void (*CAN_Call_Back)(Struct_CAN_Rx_Buffer *);
typedef struct Struct_CAN_Manage_Object {
    FDCAN_HandleTypeDef *CAN_Handler;
    Struct_CAN_Rx_Buffer Rx_Buffer;
    CAN_Call_Back Callback_Function;
} Struct_CAN_Manage_Object;
extern Struct_CAN_Manage_Object CAN1_Manage_Object;
extern Struct_CAN_Manage_Object CAN2_Manage_Object;
extern Struct_CAN_Manage_Object CAN3_Manage_Object;
/* After MX_FDCANx_Init(); NULL callback selects send-only mode.
 * Optional feedback uses CAN_Poll(), not interrupt callbacks. */
HAL_StatusTypeDef CAN_Init(FDCAN_HandleTypeDef *hcan, CAN_Call_Back callback);
HAL_StatusTypeDef CAN_Send_Data(FDCAN_HandleTypeDef *hcan, uint16_t id,
                               uint8_t *data, uint16_t length);
HAL_StatusTypeDef can_filter_mask_config(FDCAN_HandleTypeDef *hcan,
    uint8_t object_para, uint32_t id, uint32_t mask);
HAL_StatusTypeDef CAN_Poll(FDCAN_HandleTypeDef *hcan);
#ifdef __cplusplus
}
#endif
#endif
