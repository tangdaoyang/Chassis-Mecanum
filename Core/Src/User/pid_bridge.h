#ifndef PID_BRIDGE_H
#define PID_BRIDGE_H

#ifdef __cplusplus
extern "C" {
#endif

void SpeedPid_Init(float kp, float ki, float kd,
                   float integral_limit, float output_limit, float dt_seconds);
float SpeedPid_Update(float target_rpm, float actual_rpm);

#ifdef __cplusplus
}
#endif

#endif
