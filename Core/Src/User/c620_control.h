#pragma once

#include "h723/drv_can.h"

constexpr uint16_t C620_Feedback_Id = 0x201U;
extern volatile uint32_t C620_Feedback_Count;
extern volatile uint32_t C620_Control_Enable;
extern volatile uint32_t C620_Control_Mode;
extern volatile float C620_Target_Omega_DegS;
extern volatile uint32_t C620_Angle_Mode;
// Live Watch 位置角度使用 °，角速度使用 °/s。
extern volatile float C620_Target_Angle_Deg;
extern volatile float C620_Actual_Angle_Deg;
extern volatile float C620_Actual_MultiTurn_Angle_Deg;
extern volatile float C620_Actual_Omega_DegS;
extern volatile float C620_Omega_Command_DegS;
extern volatile int16_t C620_Current_Command;

void C620_Init();
void C620_OnFeedback(uint8_t *data);
void C620_ControlStep(uint32_t now);
