/* H723/C11 port of USTC-RoboWalker UART driver (yssickjgd, (c) 2022).
 * Receive-to-idle interrupts avoid implicit DMA/cache/memory assumptions.
 * CubeMX UART pins and its IRQ handler must be configured before use. */
#include "drv_uart.h"
#ifdef HAL_UART_MODULE_ENABLED
Struct_UART_Manage_Object UART1_Manage_Object = {0};
Struct_UART_Manage_Object UART2_Manage_Object = {0};
Struct_UART_Manage_Object UART3_Manage_Object = {0};
Struct_UART_Manage_Object UART4_Manage_Object = {0};
Struct_UART_Manage_Object UART5_Manage_Object = {0};
Struct_UART_Manage_Object UART6_Manage_Object = {0};
Struct_UART_Manage_Object UART7_Manage_Object = {0};
Struct_UART_Manage_Object UART8_Manage_Object = {0};
static Struct_UART_Manage_Object *UART_Object(UART_HandleTypeDef *huart)
{
    if (huart == NULL) return NULL;
#ifdef USART1
    if (huart->Instance == USART1) return &UART1_Manage_Object;
#endif
#ifdef USART2
    if (huart->Instance == USART2) return &UART2_Manage_Object;
#endif
#ifdef USART3
    if (huart->Instance == USART3) return &UART3_Manage_Object;
#endif
#ifdef UART4
    if (huart->Instance == UART4) return &UART4_Manage_Object;
#endif
#ifdef UART5
    if (huart->Instance == UART5) return &UART5_Manage_Object;
#endif
#ifdef USART6
    if (huart->Instance == USART6) return &UART6_Manage_Object;
#endif
#ifdef UART7
    if (huart->Instance == UART7) return &UART7_Manage_Object;
#endif
#ifdef UART8
    if (huart->Instance == UART8) return &UART8_Manage_Object;
#endif
    return NULL;
}
HAL_StatusTypeDef UART_Init(UART_HandleTypeDef *huart, UART_Call_Back callback,
                           uint16_t length)
{
    Struct_UART_Manage_Object *o = UART_Object(huart);
    if (o == NULL || callback == NULL || length == 0U ||
        length > UART_BUFFER_SIZE) return HAL_ERROR;
    /* This byte-buffer wrapper supports byte-aligned 8-bit payloads only. */
    if (huart->Init.WordLength != UART_WORDLENGTH_8B ||
        huart->Init.Parity != UART_PARITY_NONE) return HAL_ERROR;
    if (huart->RxState != HAL_UART_STATE_READY) return HAL_BUSY;
    o->UART_Handler = huart;
    o->Callback_Function = callback;
    o->Rx_Buffer_Length = length;
    o->LastStatus = HAL_UARTEx_ReceiveToIdle_IT(huart, o->Rx_Buffer, length);
    return o->LastStatus;
}
HAL_StatusTypeDef UART_Send_Data(UART_HandleTypeDef *huart, uint8_t *data,
                                uint16_t length)
{
    if (UART_Object(huart) == NULL || data == NULL || length == 0U)
        return HAL_ERROR;
    if (huart->Init.WordLength != UART_WORDLENGTH_8B ||
        huart->Init.Parity != UART_PARITY_NONE) return HAL_ERROR;
    return HAL_UART_Transmit_IT(huart, data, length);
}
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t size)
{
    Struct_UART_Manage_Object *o = UART_Object(huart);
    if (o == NULL || o->UART_Handler != huart ||
        o->Callback_Function == NULL) return;
    if (size == 0U || size > o->Rx_Buffer_Length) {
        o->LastStatus = HAL_ERROR;
        return;
    }
    /* Callback runs in interrupt context; do not retain the RX pointer. */
    o->Callback_Function(o->Rx_Buffer, size);
    o->LastStatus = HAL_UARTEx_ReceiveToIdle_IT(huart, o->Rx_Buffer,
                                              o->Rx_Buffer_Length);
}
#endif
