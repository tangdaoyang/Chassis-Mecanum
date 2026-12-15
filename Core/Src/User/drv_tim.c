/* H723/C11 port of USTC-RoboWalker timer callbacks (c) 2022. */
#include "drv_tim.h"
#ifdef HAL_TIM_MODULE_ENABLED
#ifdef TIM1
Struct_TIM_Manage_Object TIM1_Manage_Object = {0};
#endif
#ifdef TIM2
Struct_TIM_Manage_Object TIM2_Manage_Object = {0};
#endif
#ifdef TIM3
Struct_TIM_Manage_Object TIM3_Manage_Object = {0};
#endif
#ifdef TIM4
Struct_TIM_Manage_Object TIM4_Manage_Object = {0};
#endif
#ifdef TIM5
Struct_TIM_Manage_Object TIM5_Manage_Object = {0};
#endif
#ifdef TIM6
Struct_TIM_Manage_Object TIM6_Manage_Object = {0};
#endif
#ifdef TIM7
Struct_TIM_Manage_Object TIM7_Manage_Object = {0};
#endif
#ifdef TIM8
Struct_TIM_Manage_Object TIM8_Manage_Object = {0};
#endif
#ifdef TIM9
Struct_TIM_Manage_Object TIM9_Manage_Object = {0};
#endif
#ifdef TIM10
Struct_TIM_Manage_Object TIM10_Manage_Object = {0};
#endif
#ifdef TIM11
Struct_TIM_Manage_Object TIM11_Manage_Object = {0};
#endif
#ifdef TIM12
Struct_TIM_Manage_Object TIM12_Manage_Object = {0};
#endif
#ifdef TIM13
Struct_TIM_Manage_Object TIM13_Manage_Object = {0};
#endif
#ifdef TIM14
Struct_TIM_Manage_Object TIM14_Manage_Object = {0};
#endif
#ifdef TIM15
Struct_TIM_Manage_Object TIM15_Manage_Object = {0};
#endif
#ifdef TIM16
Struct_TIM_Manage_Object TIM16_Manage_Object = {0};
#endif
#ifdef TIM17
Struct_TIM_Manage_Object TIM17_Manage_Object = {0};
#endif
#ifdef TIM23
Struct_TIM_Manage_Object TIM23_Manage_Object = {0};
#endif
#ifdef TIM24
Struct_TIM_Manage_Object TIM24_Manage_Object = {0};
#endif
static Struct_TIM_Manage_Object *TIM_Object(TIM_HandleTypeDef *htim)
{
    if (htim == NULL) return NULL;
#ifdef TIM1
    if (htim->Instance == TIM1) return &TIM1_Manage_Object;
#endif
#ifdef TIM2
    if (htim->Instance == TIM2) return &TIM2_Manage_Object;
#endif
#ifdef TIM3
    if (htim->Instance == TIM3) return &TIM3_Manage_Object;
#endif
#ifdef TIM4
    if (htim->Instance == TIM4) return &TIM4_Manage_Object;
#endif
#ifdef TIM5
    if (htim->Instance == TIM5) return &TIM5_Manage_Object;
#endif
#ifdef TIM6
    if (htim->Instance == TIM6) return &TIM6_Manage_Object;
#endif
#ifdef TIM7
    if (htim->Instance == TIM7) return &TIM7_Manage_Object;
#endif
#ifdef TIM8
    if (htim->Instance == TIM8) return &TIM8_Manage_Object;
#endif
#ifdef TIM9
    if (htim->Instance == TIM9) return &TIM9_Manage_Object;
#endif
#ifdef TIM10
    if (htim->Instance == TIM10) return &TIM10_Manage_Object;
#endif
#ifdef TIM11
    if (htim->Instance == TIM11) return &TIM11_Manage_Object;
#endif
#ifdef TIM12
    if (htim->Instance == TIM12) return &TIM12_Manage_Object;
#endif
#ifdef TIM13
    if (htim->Instance == TIM13) return &TIM13_Manage_Object;
#endif
#ifdef TIM14
    if (htim->Instance == TIM14) return &TIM14_Manage_Object;
#endif
#ifdef TIM15
    if (htim->Instance == TIM15) return &TIM15_Manage_Object;
#endif
#ifdef TIM16
    if (htim->Instance == TIM16) return &TIM16_Manage_Object;
#endif
#ifdef TIM17
    if (htim->Instance == TIM17) return &TIM17_Manage_Object;
#endif
#ifdef TIM23
    if (htim->Instance == TIM23) return &TIM23_Manage_Object;
#endif
#ifdef TIM24
    if (htim->Instance == TIM24) return &TIM24_Manage_Object;
#endif
    return NULL;
}
HAL_StatusTypeDef TIM_Init(TIM_HandleTypeDef *htim, TIM_Call_Back callback)
{
    Struct_TIM_Manage_Object *o = TIM_Object(htim);
    if (o == NULL || callback == NULL) return HAL_ERROR;
    o->TIM_Handler = htim;
    o->Callback_Function = callback;
    /* Caller starts the timer explicitly with HAL_TIM_Base_Start_IT(). */
    return HAL_OK;
}
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    Struct_TIM_Manage_Object *o = TIM_Object(htim);
    if (o != NULL && o->TIM_Handler == htim &&
        o->Callback_Function != NULL) o->Callback_Function();
}
#endif
