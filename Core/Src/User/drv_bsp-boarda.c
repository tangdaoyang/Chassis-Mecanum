/* H723 port of USTC-RoboWalker board support (yssickjgd, (c) 2022).
 * Only the project power GPIOs are implemented; no DJI Board A peripherals. */
#include "drv_bsp-boarda.h"
void BSP_Init(void)
{
    /* MX_GPIO_Init() already sets PC13/PC14 LOW. Keep those levels.
     * Do not turn on motor power automatically. */
}
HAL_StatusTypeDef BSP_Set_PowerLevel(uint8_t output, GPIO_PinState level)
{
    if (level != GPIO_PIN_RESET && level != GPIO_PIN_SET) return HAL_ERROR;
    if (output == 1U) HAL_GPIO_WritePin(GPIOC, GPIO_PIN_14, level);
    else if (output == 2U) HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, level);
    else return HAL_ERROR;
    return HAL_OK;
}
