#ifndef DRV_BSP_BOARDA_H
#define DRV_BSP_BOARDA_H
#include "main.h"
#ifdef __cplusplus
extern "C" {
#endif
/* Project board: PC14 = output1, PC13 = output2.
 * Raw GPIO levels: verify enable polarity for your hardware revision. */
void BSP_Init(void);
HAL_StatusTypeDef BSP_Set_PowerLevel(uint8_t output, GPIO_PinState level);
#ifdef __cplusplus
}
#endif
#endif
