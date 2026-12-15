/* H723/C11 port of USTC-RoboWalker driver (yssickjgd, (c) 2022-2023). */
#ifndef DRV_UART_H
#define DRV_UART_H
#include "main.h"
#include <stddef.h>
#ifdef __cplusplus
extern "C" {
#endif
/* APIs available only after the corresponding HAL module is enabled. */
#ifdef HAL_UART_MODULE_ENABLED
#define UART_BUFFER_SIZE 256U
typedef void (*UART_Call_Back)(uint8_t *buffer, uint16_t length);
typedef struct Struct_UART_Manage_Object {
    UART_HandleTypeDef *UART_Handler;
    uint8_t Tx_Buffer[UART_BUFFER_SIZE];
    uint8_t Rx_Buffer[UART_BUFFER_SIZE];
    uint16_t Rx_Buffer_Length;
    UART_Call_Back Callback_Function;
    HAL_StatusTypeDef LastStatus;
} Struct_UART_Manage_Object;
extern Struct_UART_Manage_Object UART1_Manage_Object;
extern Struct_UART_Manage_Object UART2_Manage_Object;
extern Struct_UART_Manage_Object UART3_Manage_Object;
extern Struct_UART_Manage_Object UART4_Manage_Object;
extern Struct_UART_Manage_Object UART5_Manage_Object;
extern Struct_UART_Manage_Object UART6_Manage_Object;
extern Struct_UART_Manage_Object UART7_Manage_Object;
extern Struct_UART_Manage_Object UART8_Manage_Object;
/* After MX_USARTx_UART_Init() and NVIC setup; this port uses IT, not DMA. */
HAL_StatusTypeDef UART_Init(UART_HandleTypeDef *huart, UART_Call_Back callback,
                           uint16_t length);
/* Asynchronous: keep data alive and unchanged until TX completion. */
HAL_StatusTypeDef UART_Send_Data(UART_HandleTypeDef *huart, uint8_t *data,
                                uint16_t length);
#endif
#ifdef __cplusplus
}
#endif
#endif
