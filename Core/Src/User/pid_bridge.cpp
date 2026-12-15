#include "pid_bridge.h"
#include "alg_pid.h"

static Class_PID speed_pid;

void SpeedPid_Init(float kp, float ki, float kd,
                   float integral_limit, float output_limit, float dt_seconds)
{
    speed_pid.Init(kp, ki, kd, 0.0f, integral_limit, output_limit, dt_seconds);
}

float SpeedPid_Update(float target_rpm, float actual_rpm)
{
    speed_pid.Set_Target(target_rpm);
    speed_pid.Set_Now(actual_rpm);
    speed_pid.TIM_Adjust_PeriodElapsedCallback();
    return speed_pid.Get_Out();
}
