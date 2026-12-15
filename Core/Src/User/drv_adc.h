/* H723/C11 port of USTC-RoboWalker driver (yssickjgd, (c) 2022-2023). */
#ifndef DRV_ADC_H
#define DRV_ADC_H
#include "main.h"
#include <stddef.h>
#ifdef __cplusplus
extern "C" {
#endif
/* APIs available only after the corresponding HAL module is enabled. */
#ifdef HAL_ADC_MODULE_ENABLED
#define SAMPLE_BUFFER_SIZE 4U
typedef struct Struct_ADC_Manage_Object {
    ADC_HandleTypeDef *ADC_Handler;
    uint32_t ADC_Data[SAMPLE_BUFFER_SIZE];
} Struct_ADC_Manage_Object;
extern Struct_ADC_Manage_Object ADC1_Manage_Object;
extern Struct_ADC_Manage_Object ADC2_Manage_Object;
extern Struct_ADC_Manage_Object ADC3_Manage_Object;
/* DMA buffer location/cache and transfer alignment must be configured first. */
HAL_StatusTypeDef ADC_Init(ADC_HandleTypeDef *hadc, uint16_t sample_number);
#endif
#ifdef __cplusplus
}
#endif
#endif
