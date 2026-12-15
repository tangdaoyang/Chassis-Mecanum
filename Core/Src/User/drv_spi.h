/* H723/C11 port of USTC-RoboWalker driver (yssickjgd, (c) 2022-2023). */
#ifndef DRV_SPI_H
#define DRV_SPI_H
#include "main.h"
#include <stddef.h>
#ifdef __cplusplus
extern "C" {
#endif
/* APIs available only after the corresponding HAL module is enabled. */
#ifdef HAL_SPI_MODULE_ENABLED
#define SPI_BUFFER_SIZE 256U
typedef void (*SPI_Call_Back)(uint8_t *, uint8_t *, uint16_t);
typedef struct Struct_SPI_Manage_Object {
    SPI_HandleTypeDef *SPI_Handler;
    GPIO_TypeDef *Now_GPIOx;
    uint16_t Now_GPIO_Pin;
    uint8_t Tx_Buffer[SPI_BUFFER_SIZE];
    uint8_t Rx_Buffer[SPI_BUFFER_SIZE];
    uint16_t Now_Tx_Length;
    uint16_t Now_Rx_Length;
    SPI_Call_Back Callback_Function;
} Struct_SPI_Manage_Object;
extern Struct_SPI_Manage_Object SPI1_Manage_Object;
extern Struct_SPI_Manage_Object SPI2_Manage_Object;
extern Struct_SPI_Manage_Object SPI3_Manage_Object;
extern Struct_SPI_Manage_Object SPI4_Manage_Object;
extern Struct_SPI_Manage_Object SPI5_Manage_Object;
extern Struct_SPI_Manage_Object SPI6_Manage_Object;
HAL_StatusTypeDef SPI_Init(SPI_HandleTypeDef *hspi, SPI_Call_Back callback);
HAL_StatusTypeDef SPI_Send_Receive_Data(SPI_HandleTypeDef *hspi,
    GPIO_TypeDef *port, uint16_t pin, uint16_t tx_length, uint16_t rx_length);
void TIM_SPI_PeriodElapsedCallback(void);
#endif
#ifdef __cplusplus
}
#endif
#endif
