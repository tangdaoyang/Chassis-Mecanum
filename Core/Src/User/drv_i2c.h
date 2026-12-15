/* H723/C11 port of USTC-RoboWalker driver (yssickjgd, (c) 2022-2023). */
#ifndef DRV_I2C_H
#define DRV_I2C_H
#include "main.h"
#include <stddef.h>
#ifdef __cplusplus
extern "C" {
#endif
/* APIs available only after the corresponding HAL module is enabled. */
#ifdef HAL_I2C_MODULE_ENABLED
/* Original module has no functions; use HAL_I2C_* with CubeMX handles. */
#endif
#ifdef __cplusplus
}
#endif
#endif
