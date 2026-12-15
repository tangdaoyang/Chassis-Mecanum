/* H723/C11 port of USTC-RoboWalker SPI driver (c) 2022.
 * Polling transfers avoid DMA memory/cache assumptions. Timeout is 100 ms.
 * Configure an 8-bit SPI master and active-low software chip select first. */
#include "drv_spi.h"
#ifdef HAL_SPI_MODULE_ENABLED
Struct_SPI_Manage_Object SPI1_Manage_Object = {0};
Struct_SPI_Manage_Object SPI2_Manage_Object = {0};
Struct_SPI_Manage_Object SPI3_Manage_Object = {0};
Struct_SPI_Manage_Object SPI4_Manage_Object = {0};
Struct_SPI_Manage_Object SPI5_Manage_Object = {0};
Struct_SPI_Manage_Object SPI6_Manage_Object = {0};
static Struct_SPI_Manage_Object *SPI_Object(SPI_HandleTypeDef *hspi)
{
    if (hspi == NULL) return NULL;
#ifdef SPI1
    if (hspi->Instance == SPI1) return &SPI1_Manage_Object;
#endif
#ifdef SPI2
    if (hspi->Instance == SPI2) return &SPI2_Manage_Object;
#endif
#ifdef SPI3
    if (hspi->Instance == SPI3) return &SPI3_Manage_Object;
#endif
#ifdef SPI4
    if (hspi->Instance == SPI4) return &SPI4_Manage_Object;
#endif
#ifdef SPI5
    if (hspi->Instance == SPI5) return &SPI5_Manage_Object;
#endif
#ifdef SPI6
    if (hspi->Instance == SPI6) return &SPI6_Manage_Object;
#endif
    return NULL;
}
HAL_StatusTypeDef SPI_Init(SPI_HandleTypeDef *hspi, SPI_Call_Back callback)
{
    Struct_SPI_Manage_Object *o = SPI_Object(hspi);
    if (o == NULL) return HAL_ERROR;
    o->SPI_Handler = hspi;
    o->Callback_Function = callback;
    return HAL_OK;
}
HAL_StatusTypeDef SPI_Send_Receive_Data(SPI_HandleTypeDef *hspi,
    GPIO_TypeDef *port, uint16_t pin, uint16_t tx, uint16_t rx)
{
    Struct_SPI_Manage_Object *o = SPI_Object(hspi);
    uint32_t total = (uint32_t)tx + rx;
    if (o == NULL || o->SPI_Handler != hspi || port == NULL ||
        pin == 0U || total == 0U || total > SPI_BUFFER_SIZE)
        return HAL_ERROR;
    if (hspi->Init.DataSize != SPI_DATASIZE_8BIT) return HAL_ERROR;
    if (HAL_SPI_GetState(hspi) != HAL_SPI_STATE_READY) return HAL_BUSY;
    o->Now_GPIOx = port;
    o->Now_GPIO_Pin = pin;
    o->Now_Tx_Length = tx;
    o->Now_Rx_Length = rx;
    for (uint32_t i = tx; i < total; ++i) o->Tx_Buffer[i] = 0U;
    HAL_GPIO_WritePin(port, pin, GPIO_PIN_RESET);
    HAL_StatusTypeDef status = HAL_SPI_TransmitReceive(hspi,
        o->Tx_Buffer, o->Rx_Buffer, (uint16_t)total, 100U);
    HAL_GPIO_WritePin(port, pin, GPIO_PIN_SET);
    if (status == HAL_OK && o->Callback_Function != NULL)
        o->Callback_Function(o->Tx_Buffer, o->Rx_Buffer, tx);
    return status;
}
void TIM_SPI_PeriodElapsedCallback(void) {}
#endif
