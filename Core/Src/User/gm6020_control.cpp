#include "gm6020_control.h"

#include "alg_pid.h"
#include "h723/drv_can.h"
#include <math.h>

static Class_PID pid_angle;
static Class_PID pid_omega;
int16_t Output;
volatile uint16_t GM6020_Encoder;
volatile int16_t GM6020_Speed_Rpm;
volatile int16_t GM6020_Torque;
volatile uint8_t GM6020_Temperature;
volatile uint32_t GM6020_Feedback_Count;
float GM6020_Actual_Omega_DegS;
volatile float GM6020_Target_Angle_Deg = 0.0f;
volatile float GM6020_Actual_Angle_Deg = 0.0f;
enum GM6020_Mode : uint32_t { GM6020_SPEED = 0U, GM6020_ANGLE = 1U };
volatile uint32_t GM6020_Control_Mode = GM6020_ANGLE;
volatile float GM6020_Omega_Command_DegS;
volatile uint32_t GM6020_Auto_Ki_Enable = 1U;
volatile uint32_t GM6020_Adaptive_Ki_Enable = 1U;
volatile float GM6020_Active_Ki;
volatile uint32_t GM6020_Speed_Transient_Enable = 1U;
volatile float GM6020_Speed_Transient_Output;
volatile float GM6020_Target_Omega_DegS;
volatile uint32_t GM6020_Control_Enable;
static constexpr uint16_t GM6020_Voltage_Command_Id = 0x1FFU;
static constexpr float GM6020_Output_Limit = 25000.0f;
static constexpr uint32_t GM6020_Feedback_Timeout_Ms = 20U;
static uint32_t gm6020_feedback_tick;
static bool gm6020_feedback_received;
static bool gm6020_angle_valid;
static bool gm6020_stop_pending;

// GM6020 多圈角度反馈和角度环到位回差。
static constexpr int32_t GM6020_Counts_Per_Rev = 8192;
static constexpr float GM6020_Angle_Enter_Deg = 0.005f / DEG_TO_RAD;
static constexpr float GM6020_Angle_Exit_Deg = 0.010f / DEG_TO_RAD;
static uint16_t gm6020_previous_encoder;
static int64_t gm6020_total_counts;
static bool gm6020_angle_in_deadband;

// 由正向实测点生成的保形三次插值，速度单位为 rad/s。
struct GM6020_Ki_Knot
{
  float omega;
  float ki;
  float slope;
};

static constexpr GM6020_Ki_Knot gm6020_ki_knots[] = {
  {2.0f, 28.0f, 8.0f},
  {4.0f, 40.0f, 0.0f},
  {8.0f, 40.0f, 0.0f},
  {10.0f, 43.0f, 2.1f},
  {12.0f, 50.0f, 42.0f / 13.0f},
  {14.0f, 56.0f, 1.5f},
  {16.0f, 58.0f, 4.0f / 3.0f},
  {18.0f, 62.0f, 4.0f / 3.0f},
  {20.0f, 64.0f, 1.0f},
  {24.0f, 68.0f, 1.0f},
};

static float GM6020_Fit_Ki(float omega)
{
  const auto &first = gm6020_ki_knots[0];
  if (omega <= first.omega)
  {
    return first.ki;
  }

  constexpr size_t last = sizeof(gm6020_ki_knots) / sizeof(gm6020_ki_knots[0]) - 1U;
  for (size_t i = 1; i <= last; ++i)
  {
    const auto &right = gm6020_ki_knots[i];
    if (omega <= right.omega)
    {
      const auto &left = gm6020_ki_knots[i - 1U];
      const float width = right.omega - left.omega;
      const float t = (omega - left.omega) / width;
      const float u = 1.0f - t;
      return u * u * ((1.0f + 2.0f * t) * left.ki + t * width * left.slope) +
             t * t * ((1.0f + 2.0f * u) * right.ki - u * width * right.slope);
    }
  }
  return gm6020_ki_knots[last].ki;
}

struct GM6020_Ki_Adaptation
{
  float target = 0.0f;
  float scale = 1.0f;
  uint32_t underspeed_cycles = 0U;

  float Update(float command, float error, bool hold_integral, float integral_output)
  {
    constexpr float error_band = 0.3f;
    constexpr float ki_hold_band = 0.20f;
    constexpr uint32_t delay_cycles = 5U; // 控制周期约为 1 ms。
    constexpr float rise_step = 0.10f;
    constexpr float fall_step = 0.0005f;
    constexpr float max_scale = 3.0f;
    if (command != target)
    {
      target = command;
      scale = 1.0f;
      underspeed_cycles = 0U;
    }

    // 接近目标时保持当前 Ki，并重新累计下一次连续欠速时间。
    if (Math_Abs(error) <= ki_hold_band)
    {
      underspeed_cycles = 0U;
      return scale;
    }

    if (error > error_band && !hold_integral)
    {
      if (underspeed_cycles < delay_cycles)
      {
        ++underspeed_cycles;
      }
      else
      {
        scale += rise_step;
      }
    }
    else
    {
      underspeed_cycles = 0U;
      // 超速且正向积分尚在时，保持增益，让负误差先消减积分。
      if (error >= -error_band || integral_output <= 0.0f)
      {
        scale -= fall_step;
      }
    }
    Math_Constrain(&scale, 1.0f, max_scale);
    return scale;
  }
};

struct GM6020_Speed_Transition
{
  float previous_target = 0.0f;
  float step_output = 0.0f;
  uint32_t start_tick = 0U;
  bool reducing_speed = false;

  float Update(uint32_t now, float target, float speed_error)
  {
    constexpr float min_step = 0.30f;
    constexpr float exit_error = 0.20f;
    constexpr float full_error = 1.5f;
    constexpr float output_per_rad_s = 420.0f;
    constexpr float max_output = 2400.0f;
    constexpr float output_rise_per_ms = 180.0f;
    constexpr uint32_t fade_start_ms = 400U;
    constexpr uint32_t duration_ms = 800U;

    if (target != previous_target)
    {
      const float delta = target - previous_target;
      reducing_speed = Math_Abs(target) < Math_Abs(previous_target) ||
                       target * previous_target < 0.0f;
      previous_target = target;
      step_output = Math_Abs(delta) >= min_step ? delta * output_per_rad_s : 0.0f;
      Math_Constrain(&step_output, -max_output, max_output);
      start_tick = now;
    }

    if (step_output == 0.0f)
    {
      return 0.0f;
    }

    const float direction = step_output > 0.0f ? 1.0f : -1.0f;
    const float remaining_error = direction * speed_error;
    const uint32_t elapsed = now - start_tick;
    // 到达目标附近或超时后结束本次补偿，速度反馈波动不会重新触发。
    if (remaining_error <= exit_error || elapsed >= duration_ms)
    {
      step_output = 0.0f;
      return 0.0f;
    }

    float weight = (remaining_error - exit_error) / (full_error - exit_error);
    Math_Constrain(&weight, 0.0f, 1.0f);
    const float fade = elapsed <= fade_start_ms ? 1.0f :
                       (float)(duration_ms - elapsed) / (duration_ms - fade_start_ms);
    const float ramp_limit = output_rise_per_ms * (elapsed + 1U);
    return direction * fminf(Math_Abs(step_output), ramp_limit) * weight * fade;
  }
};

void GM6020_Init()
{
  pid_angle.Init(20.0f, 16.0f, 0.0f, 0.0f, 3.0f, 20.0f, 0.001f);
  pid_omega.Init(200.0f, 0.0f, 0.0f, 0.0f, GM6020_Output_Limit, GM6020_Output_Limit, 0.001f);
}

void GM6020_OnFeedback(const uint8_t *data)
{
  const uint16_t encoder = (uint16_t)((data[0] << 8) | data[1]);
  if (encoder >= GM6020_Counts_Per_Rev)
  {
    return;
  }
  const uint32_t feedback_tick = HAL_GetTick();
  const bool first_feedback = !gm6020_feedback_received;
  if (!first_feedback && feedback_tick - gm6020_feedback_tick >= GM6020_Feedback_Timeout_Ms)
  {
    gm6020_angle_valid = false;
    GM6020_Control_Enable = 0U;
  }

  if (first_feedback)
  {
    gm6020_total_counts = 0;
    gm6020_angle_valid = true;
  }
  else if (gm6020_angle_valid)
  {
    int32_t delta = (int32_t)encoder - (int32_t)gm6020_previous_encoder;
    constexpr int32_t half_rev = GM6020_Counts_Per_Rev / 2;
    if (delta == half_rev || delta == -half_rev)
    {
      gm6020_angle_valid = false;
      delta = 0;
    }
    else if (delta > half_rev)
    {
      delta -= GM6020_Counts_Per_Rev;
    }
    else if (delta < -half_rev)
    {
      delta += GM6020_Counts_Per_Rev;
    }
    gm6020_total_counts += delta;
  }
  gm6020_previous_encoder = encoder;
  GM6020_Encoder = encoder;
  GM6020_Actual_Angle_Deg = (float)gm6020_total_counts * (360.0f / GM6020_Counts_Per_Rev);
  GM6020_Speed_Rpm = (int16_t)((data[2] << 8) | data[3]);
  GM6020_Torque = (int16_t)((data[4] << 8) | data[5]);
  GM6020_Temperature = data[6];
  ++GM6020_Feedback_Count;
  gm6020_feedback_tick = feedback_tick;
  gm6020_feedback_received = true;
}

void GM6020_UpdateSpeedTelemetry()
{
  GM6020_Actual_Omega_DegS = GM6020_Speed_Rpm * RPM_TO_DEGPS;//角度转换
}

void GM6020_Set_Kp(float gain)
{
  pid_omega.Set_K_P(gain);
}

void GM6020_Set_Ki(float gain)
{
  pid_omega.Set_K_I(gain);
}

void GM6020_Set_Kd(float gain)
{
  pid_omega.Set_K_D(gain);
}

void GM6020_ControlStep(uint32_t now)
{
  const uint32_t mode = GM6020_Control_Mode;
  static uint32_t previous_mode = GM6020_ANGLE;
  static float previous_ki = 0.0f;
  static GM6020_Ki_Adaptation adaptive_ki;
  static GM6020_Speed_Transition speed_transition;
  if (mode != previous_mode)
  {
    gm6020_angle_in_deadband = false;
    pid_angle.Set_Integral_Error(0.0f);
    pid_omega.Set_Integral_Error(0.0f);
    previous_mode = mode;
  }
  const bool feedback_stale = !gm6020_feedback_received ||
      now - gm6020_feedback_tick >= GM6020_Feedback_Timeout_Ms;
  if (feedback_stale)
  {
    gm6020_angle_valid = false;
  }
  if ((mode != GM6020_SPEED && mode != GM6020_ANGLE) || feedback_stale ||
      (mode == GM6020_ANGLE && !gm6020_angle_valid))
  {
    GM6020_Control_Enable = 0U;
  }

  const int16_t previous_output = Output;
  Output = 0;
  GM6020_Speed_Transient_Output = 0.0f;
  if (GM6020_Control_Enable != 0U)
  {
    // Live Watch 使用 °/s，速度内环和 Ki 拟合沿用 rad/s。
    float omega_command = GM6020_Target_Omega_DegS * DEG_TO_RAD;
    if (mode == GM6020_ANGLE)
    {
      // 根据角度误差生成速度指令，到位后使用回差抑制反复修正。
      const float angle_error = GM6020_Target_Angle_Deg - GM6020_Actual_Angle_Deg;
      const float abs_error = Math_Abs(angle_error);
      if (abs_error <= GM6020_Angle_Enter_Deg)
      {
        gm6020_angle_in_deadband = true;
      }
      else if (abs_error >= GM6020_Angle_Exit_Deg)
      {
        gm6020_angle_in_deadband = false;
      }
      if (gm6020_angle_in_deadband)
      {
        pid_angle.Set_Integral_Error(0.0f);
        omega_command = 0.0f;
      }
      else
      {
        pid_angle.Set_Target(angle_error * DEG_TO_RAD);
        pid_angle.Set_Now(0.0f);
        pid_angle.TIM_Adjust_PeriodElapsedCallback();
        omega_command = pid_angle.Get_Out();
      }
    }
    GM6020_Omega_Command_DegS = omega_command * RAD_TO_DEG;
    const bool use_auto_ki = mode == GM6020_SPEED && GM6020_Auto_Ki_Enable != 0U &&
                             isfinite(omega_command) && omega_command != 0.0f;
    float ki = pid_omega.Get_K_I();
    if (use_auto_ki)
    {
      constexpr float low_speed_boost = 72.0f;
      constexpr float full_boost_speed = 2.0f;
      constexpr float boost_end_speed = 8.0f;
      float boost_weight = (boost_end_speed - fabsf(omega_command)) / (boost_end_speed - full_boost_speed);
      Math_Constrain(&boost_weight, 0.0f, 1.0f);
      ki = GM6020_Fit_Ki(fabsf(omega_command)) + low_speed_boost * boost_weight;
    }
    const float measured_omega = GM6020_Speed_Rpm * RPM_TO_RADPS;
    const float speed_error = omega_command - measured_omega;
    float transient_output = 0.0f;
    float proportional_boost = 0.0f;
    if (mode == GM6020_SPEED && GM6020_Speed_Transient_Enable != 0U && isfinite(omega_command))
    {
      transient_output = speed_transition.Update(now, omega_command, speed_error);
      constexpr float boost_threshold = 0.5f;
      constexpr float boost_kp = 200.0f;
      constexpr float boost_limit = 2000.0f;
      const float excess_error = fmaxf(Math_Abs(speed_error) - boost_threshold, 0.0f);
      proportional_boost = copysignf(fminf(boost_kp * excess_error, boost_limit), speed_error);
    }
    else
    {
      speed_transition = {};
    }

    const bool adapt = use_auto_ki && GM6020_Adaptive_Ki_Enable != 0U;
    const bool hold_integral = mode == GM6020_SPEED &&
        ((previous_output >= GM6020_Output_Limit && speed_error > 0.0f) ||
         (previous_output <= -GM6020_Output_Limit && speed_error < 0.0f));
    if (adapt)
    {
      const float direction = copysignf(1.0f, omega_command);
      ki *= adaptive_ki.Update(omega_command, direction * speed_error, hold_integral,
                               direction * previous_ki * pid_omega.Get_Integral_Error());
    }
    else
    {
      adaptive_ki = {};
    }
    if (ki != previous_ki)
    {
      // 保持 Ki * Integral_Error，避免增益变化时积分输出跳变。
      const float integral_error = ki != 0.0f && previous_ki != 0.0f
          ? (previous_ki * pid_omega.Get_Integral_Error()) / ki
          : 0.0f;
      pid_omega.Set_Integral_Error(integral_error);
      previous_ki = ki;
    }
    if (speed_transition.reducing_speed && transient_output != 0.0f && ki != 0.0f)
    {
      constexpr float integral_release_per_cycle = 6.0f;
      const float integral_output = ki * pid_omega.Get_Integral_Error();
      // 降速时加快释放仍在推动原运动方向的积分，最多减到零。
      if (integral_output * transient_output < 0.0f && integral_output * measured_omega > 0.0f)
      {
        const float release = fminf(Math_Abs(integral_output), integral_release_per_cycle);
        pid_omega.Set_Integral_Error((integral_output - copysignf(release, integral_output)) / ki);
      }
    }
    GM6020_Active_Ki = ki;
    pid_omega.Set_Target(omega_command);
    pid_omega.Set_Now(measured_omega);
    pid_omega.TIM_Adjust_PeriodElapsedCallback(ki, hold_integral);
    float command = pid_omega.Get_Out() + proportional_boost + transient_output;
    if (isfinite(command))
    {
      Math_Constrain(&command, -GM6020_Output_Limit, GM6020_Output_Limit);
      Output = (int16_t)command;
      GM6020_Speed_Transient_Output = transient_output;
    }
    else
    {
      GM6020_Control_Enable = 0U;
    }
  }
  else
  {
    GM6020_Omega_Command_DegS = 0.0f;
    GM6020_Active_Ki = 0.0f;
    adaptive_ki = {};
    speed_transition = {};
    gm6020_angle_in_deadband = false;
    pid_angle.Set_Integral_Error(0.0f);
    pid_omega.Set_Integral_Error(0.0f);
  }

  //输出参数到电机
  if (GM6020_Control_Enable != 0U || gm6020_stop_pending)
  {
    const uint16_t command = (uint16_t)Output;
    uint8_t tx_data[8] = {(uint8_t)(command >> 8), (uint8_t)command};
    const HAL_StatusTypeDef status =
        CAN_Send_Data(&hfdcan1, GM6020_Voltage_Command_Id, tx_data, sizeof(tx_data));
    if (status == HAL_OK)
    {
      gm6020_stop_pending = (Output != 0);
    }
    else
    {
      GM6020_Control_Enable = 0U;
    }
  }
}
