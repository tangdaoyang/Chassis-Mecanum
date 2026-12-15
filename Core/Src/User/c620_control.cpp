#include "c620_control.h"

#include "dvc_djimotor.h"
#include "fdcan.h"
#include <math.h>

namespace
{
constexpr uint16_t Current_Command_Id = 0x200U;
constexpr uint16_t Encoder_Counts_Per_Rev = 8192U;
constexpr float M3508_Gear_Ratio = 3591.0f / 187.0f;
constexpr uint32_t Feedback_Timeout_Ms = 20U;
constexpr float Omega_Limit = 4.0f;
constexpr float Current_Limit = 2000.0f;
constexpr float Angle_Integral_Limit = 0.5f;
constexpr float Omega_Integral_Limit = 500.0f;
constexpr float Full_Turn_Deg = 360.0f;
constexpr float Encoder_Step_Deg = Full_Turn_Deg / Encoder_Counts_Per_Rev;
constexpr float Half_Turn_Deg = Full_Turn_Deg / 2.0f;
constexpr float Half_Turn_Tolerance_Deg = 0.1f;
enum ControlMode : uint32_t { Speed = 0U, Angle = 1U };
enum AngleMode : uint32_t { MultiTurn = 0U, ShortestPath = 1U };

uint32_t last_feedback_tick;
bool angle_reference_valid;
bool zero_frame_pending;
float angle_reference;
uint32_t previous_mode = MultiTurn;
uint32_t previous_control_mode = Angle;
}

static Class_DJI_Motor_C620 c620_motor;
volatile uint32_t C620_Feedback_Count;
volatile uint32_t C620_Control_Enable;
volatile uint32_t C620_Control_Mode = Angle;
volatile float C620_Target_Omega_DegS;
volatile uint32_t C620_Angle_Mode = MultiTurn;
volatile float C620_Target_Angle_Deg;
volatile float C620_Actual_Angle_Deg;
volatile float C620_Actual_MultiTurn_Angle_Deg;
volatile float C620_Actual_Omega_DegS;
volatile float C620_Omega_Command_DegS;
volatile int16_t C620_Current_Command;

//初始化C620电调控制的M3508电机
void C620_Init()
{
  // 使用 C620 类自带的 P19 减速比，角度和转速均以输出轴为基准。
  c620_motor.Init(&hfdcan1, DJI_Motor_ID_0x201, DJI_Motor_Control_Method_OMEGA, M3508_Gear_Ratio);
  //角度环PID
  c620_motor.PID_Angle.Init(3.0f, 2.0f, 0.0f, 0.0f, Angle_Integral_Limit, Omega_Limit, 0.001f);
  //角速度环PID
  c620_motor.PID_Omega.Init(1000.0f, 10.0f, 0.0f, 0.0f, Omega_Integral_Limit, Current_Limit, 0.001f);
}

void C620_OnFeedback(uint8_t *data)
{
  const uint16_t encoder = (uint16_t)((data[0] << 8) | data[1]);
  if (encoder >= Encoder_Counts_Per_Rev)
  {
    return;
  }

  const uint32_t tick = HAL_GetTick();
  //检测CAN反馈是否超时
  if (angle_reference_valid && tick - last_feedback_tick >= Feedback_Timeout_Ms/*20ms*/)
  {
    // 断帧期间可能丢圈，停控并重新建立角度参考。
    C620_Control_Enable = 0U;//关闭使能
    angle_reference_valid = false;
  }
  if (!angle_reference_valid)//!逻辑取反，参考角度无效
  {
    c620_motor.Init(&hfdcan1, DJI_Motor_ID_0x201, DJI_Motor_Control_Method_OMEGA, M3508_Gear_Ratio);
  }
  c620_motor.CAN_RxCpltCallback(data);//解析完整CAN反馈数据
  const float angle = c620_motor.Get_Now_Angle();
  //以第一次接收到有效反馈时的角度作为零点参考
  if (!angle_reference_valid)
  {
    angle_reference = angle;
    angle_reference_valid = true;
  }
  C620_Actual_MultiTurn_Angle_Deg = (angle - angle_reference) * M3508_Gear_Ratio;//实际角度相对于参考零点的差值
  const float single_turn_angle = fmodf(C620_Actual_MultiTurn_Angle_Deg, Full_Turn_Deg);
  C620_Actual_Angle_Deg = (single_turn_angle == 0.0f) ? 0.0f : single_turn_angle;
  C620_Actual_Omega_DegS = c620_motor.Get_Now_Omega() * RAD_TO_DEG;
  last_feedback_tick = tick;//记录反馈时间
  ++C620_Feedback_Count;//更新反馈次数
}

void C620_ControlStep(uint32_t now)
{
  const uint32_t control_mode = C620_Control_Mode;
  const uint32_t mode = C620_Angle_Mode;
  const float target = (control_mode == Speed) ? C620_Target_Omega_DegS * DEG_TO_RAD : C620_Target_Angle_Deg;
  //检测CAN反馈是否超时
  if (angle_reference_valid && now - last_feedback_tick >= Feedback_Timeout_Ms)
  {
    angle_reference_valid = false;
    C620_Control_Enable = 0U;
  }
  if (!angle_reference_valid || !isfinite(target) ||
      (control_mode != Speed && control_mode != Angle) ||
      control_mode != previous_control_mode ||
      (control_mode == Angle &&
       ((mode != MultiTurn && mode != ShortestPath) || mode != previous_mode)))
    //参考角度无效或目标角度不是有限值或控制模式不合法或控制模式发生变化
  {
    C620_Control_Enable = 0U;
  }
  previous_control_mode = control_mode;
  previous_mode = mode;//更新previous_mode
  //初始化
  C620_Current_Command = 0;
  C620_Omega_Command_DegS = 0.0f;
  if (C620_Control_Enable != 0U)//使能
  {
    float omega = target;
    bool angle_reached = false;
    if (control_mode == Angle)
    {
      float angle_error = target - C620_Actual_MultiTurn_Angle_Deg;
      if (mode == ShortestPath)//ShortestPath = 1
      {
        angle_error = fmodf(angle_error, Full_Turn_Deg);//取余，使误差被控制到一个完整的圆周范围内
        if (angle_error > Half_Turn_Deg + Half_Turn_Tolerance_Deg)
        {
          angle_error -= Full_Turn_Deg;
        }
        else if (angle_error < -Half_Turn_Deg - Half_Turn_Tolerance_Deg)
        {
          angle_error += Full_Turn_Deg;
        }
      }

      // 两级 PID 分别计算目标角速度和电流指令。
      angle_reached = fabsf(angle_error) <= Encoder_Step_Deg;
      const float previous_omega = c620_motor.PID_Angle.Get_Out();
      if (angle_reached || previous_omega * angle_error < 0.0f)
      {
        c620_motor.PID_Angle.Set_Integral_Error(0.0f);
        c620_motor.PID_Omega.Set_Integral_Error(0.0f);
      }
      const bool angle_saturated = (previous_omega >= Omega_Limit && angle_error > 0.0f) ||
                                   (previous_omega <= -Omega_Limit && angle_error < 0.0f);
      const float output_shaft_angle_error = angle_reached ? 0.0f : angle_error / M3508_Gear_Ratio;
      c620_motor.PID_Angle.Set_Target(output_shaft_angle_error);//设置目标值
      c620_motor.PID_Angle.Set_Now(0.0f);//设置当前反馈值
      c620_motor.PID_Angle.TIM_Adjust_PeriodElapsedCallback(
          c620_motor.PID_Angle.Get_K_I(), angle_reached || angle_saturated);//执行一次PID计算
      omega = angle_reached ? 0.0f : c620_motor.PID_Angle.Get_Out();//输出PID结果
    }
    Math_Constrain(&omega, -Omega_Limit, Omega_Limit);
    C620_Omega_Command_DegS = omega * RAD_TO_DEG;
    c620_motor.PID_Omega.Set_Target(omega);
    c620_motor.PID_Omega.Set_Now(c620_motor.Get_Now_Omega());
    c620_motor.PID_Omega.TIM_Adjust_PeriodElapsedCallback(
        c620_motor.PID_Omega.Get_K_I(), angle_reached);
    const float current = c620_motor.PID_Omega.Get_Out();
    if (isfinite(current) && current >= -Current_Limit && current <= Current_Limit)//OmegaPID输出在限定范围内
    {
      C620_Current_Command = (int16_t)current;
    }
    else
    {
      C620_Control_Enable = 0U;
      C620_Omega_Command_DegS = 0.0f;
    }
  }
  else//未使能
  {
    c620_motor.PID_Angle.Set_Integral_Error(0.0f);
    c620_motor.PID_Omega.Set_Integral_Error(0.0f);
  }

  if (C620_Control_Enable != 0U || zero_frame_pending)
  {
    // ID 1 使用 0x200 的前两个字节，有符号指令按高字节在前编码。
    const uint16_t command = (uint16_t)C620_Current_Command;
    uint8_t data[8] = {(uint8_t)(command >> 8), (uint8_t)command};
    if (CAN_Send_Data(&hfdcan1, Current_Command_Id, data, sizeof(data)) == HAL_OK)
    {
      zero_frame_pending = (command != 0U);
    }
    else
    {
      C620_Control_Enable = 0U;
    }
  }
}
