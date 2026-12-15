/* H723/C11 port of USTC-RoboWalker ADC driver (c) 2023.
 * Before DMA use, place ADC_Data in DMA-accessible, coherent SRAM;
 * default linker placement is not guaranteed suitable. */
#include "drv_adc.h"
#ifdef HAL_ADC_MODULE_ENABLED
Struct_ADC_Manage_Object ADC1_Manage_Object = {0};
Struct_ADC_Manage_Object ADC2_Manage_Object = {0};
Struct_ADC_Manage_Object ADC3_Manage_Object = {0};
HAL_StatusTypeDef ADC_Init(ADC_HandleTypeDef *hadc, uint16_t count)
{
    Struct_ADC_Manage_Object *o = NULL;
    if (hadc == NULL || count == 0U || count > SAMPLE_BUFFER_SIZE ||
        hadc->DMA_Handle == NULL) return HAL_ERROR;
    if (hadc->Instance == ADC1) o = &ADC1_Manage_Object;
    else if (hadc->Instance == ADC2) o = &ADC2_Manage_Object;
    else if (hadc->Instance == ADC3) o = &ADC3_Manage_Object;
    if (o == NULL) return HAL_ERROR;
    o->ADC_Handler = hadc;
    return HAL_ADC_Start_DMA(hadc, o->ADC_Data, count);
}
#endif
