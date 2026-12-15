/* H723/C11 port of USTC-RoboWalker driver (yssickjgd, (c) 2022-2023). */
#ifndef DRV_TIM_H
#define DRV_TIM_H
#include "main.h"
#include <stddef.h>
#ifdef __cplusplus
extern "C" {
#endif
/* APIs available only after the corresponding HAL module is enabled. */
#ifdef HAL_TIM_MODULE_ENABLED
typedef void (*TIM_Call_Back)(void);
typedef struct Struct_TIM_Manage_Object {
    TIM_HandleTypeDef *TIM_Handler;
    TIM_Call_Back Callback_Function;
} Struct_TIM_Manage_Object;
#ifdef TIM1
extern Struct_TIM_Manage_Object TIM1_Manage_Object;
#endif
#ifdef TIM2
extern Struct_TIM_Manage_Object TIM2_Manage_Object;
#endif
#ifdef TIM3
extern Struct_TIM_Manage_Object TIM3_Manage_Object;
#endif
#ifdef TIM4
extern Struct_TIM_Manage_Object TIM4_Manage_Object;
#endif
#ifdef TIM5
extern Struct_TIM_Manage_Object TIM5_Manage_Object;
#endif
#ifdef TIM6
extern Struct_TIM_Manage_Object TIM6_Manage_Object;
#endif
#ifdef TIM7
extern Struct_TIM_Manage_Object TIM7_Manage_Object;
#endif
#ifdef TIM8
extern Struct_TIM_Manage_Object TIM8_Manage_Object;
#endif
#ifdef TIM9
extern Struct_TIM_Manage_Object TIM9_Manage_Object;
#endif
#ifdef TIM10
extern Struct_TIM_Manage_Object TIM10_Manage_Object;
#endif
#ifdef TIM11
extern Struct_TIM_Manage_Object TIM11_Manage_Object;
#endif
#ifdef TIM12
extern Struct_TIM_Manage_Object TIM12_Manage_Object;
#endif
#ifdef TIM13
extern Struct_TIM_Manage_Object TIM13_Manage_Object;
#endif
#ifdef TIM14
extern Struct_TIM_Manage_Object TIM14_Manage_Object;
#endif
#ifdef TIM15
extern Struct_TIM_Manage_Object TIM15_Manage_Object;
#endif
#ifdef TIM16
extern Struct_TIM_Manage_Object TIM16_Manage_Object;
#endif
#ifdef TIM17
extern Struct_TIM_Manage_Object TIM17_Manage_Object;
#endif
#ifdef TIM23
extern Struct_TIM_Manage_Object TIM23_Manage_Object;
#endif
#ifdef TIM24
extern Struct_TIM_Manage_Object TIM24_Manage_Object;
#endif
HAL_StatusTypeDef TIM_Init(TIM_HandleTypeDef *htim, TIM_Call_Back callback);
#endif
#ifdef __cplusplus
}
#endif
#endif
