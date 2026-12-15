#pragma once

#include <stdint.h>

constexpr uint16_t GM6020_Feedback_Id = 0x205U;

extern volatile uint16_t GM6020_Encoder;
extern volatile int16_t GM6020_Speed_Rpm;
extern volatile int16_t GM6020_Torque;
extern volatile uint8_t GM6020_Temperature;
extern volatile uint32_t GM6020_Feedback_Count;
// Live Watch 的位置使用度，角速度使用度每秒。
extern float GM6020_Actual_Omega_DegS;
extern volatile float GM6020_Target_Angle_Deg;
extern volatile float GM6020_Actual_Angle_Deg;
extern volatile uint32_t GM6020_Control_Mode;
extern volatile float GM6020_Omega_Command_DegS;
extern volatile uint32_t GM6020_Auto_Ki_Enable;
extern volatile uint32_t GM6020_Adaptive_Ki_Enable;
extern volatile float GM6020_Active_Ki;
extern volatile uint32_t GM6020_Speed_Transient_Enable;
extern volatile float GM6020_Speed_Transient_Output;
extern volatile float GM6020_Target_Omega_DegS;
extern volatile uint32_t GM6020_Control_Enable;
extern int16_t Output;

void GM6020_Init();
// 由 CAN 回调验证标准数据帧长度后传入 8 字节反馈。
void GM6020_OnFeedback(const uint8_t *data);
void GM6020_UpdateSpeedTelemetry();
void GM6020_Set_Kp(float gain);
void GM6020_Set_Ki(float gain);
void GM6020_Set_Kd(float gain);
void GM6020_ControlStep(uint32_t now);
