#include "chassis_motor.h"

#include "algorithm"
#include "cmath"
#include "dvc_djimotor.h"
#include <array>
#include <cstddef>
#include <cstdint>
#include "remote_control.h"
#include "stm32h7xx_hal_def.h"

// Live Watch 显示遥控请求，独立于轮径配置、反馈和实际使能状态。
volatile robot::chassis::ChassisVelCmd g_chassis_request{};
volatile bool g_chassis_enabled = false;

// Live Watch 按 0x201 到 0x204 排列，依次为左前、右前、左后、右后。
struct ChassisWheelWatch {
    float actual_rpm;               // 减速箱输出轴转速，方向与速度环一致
    float target_rpm;               // 本周期生效的轮速目标
    int16_t output_current_raw;     // 0x200 成功提交的有符号电流指令
    int16_t feedback_current_raw;   // 电调反馈的原始电流值
    bool online;                    // 最近 20 ms 内有有效反馈
};
volatile ChassisWheelWatch g_chassis_wheels[4]{};

namespace  {
//枚举类型函数打包四个电机ID
constexpr Enum_DJI_Motor_ID Ids[] = {
    DJI_Motor_ID_0x201, DJI_Motor_ID_0x202,
    DJI_Motor_ID_0x203, DJI_Motor_ID_0x204
   };
struct Wheel{
    Class_DJI_Motor_C620 motor;//C620参数打包
     uint32_t last_rx = 0;
    bool seen = false;
};
std::array<Wheel, 4U> wheels{};
constexpr uint32_t FeedbackTimeoutMs = 20U;
constexpr int Direction[4] = {+1, -1, -1, +1};  // 实车逐轮确认
constexpr float RadSToRpm = 1.0f / RPM_TO_RADPS;

float stick(int16_t raw)
{
    const float x = std::clamp(raw / 1000.0f, -1.0f, 1.0f);
    return std::fabs(x) < 0.05f ? 0.0f : x;
}

float gearScale(uint16_t gear)
{
    // rc-tune 默认三档为 0/1/2，也支持分档值 0/500/1000。
    switch (gear) {
        case 1U: case 500U:  return 0.5f;
        case 2U: case 1000U: return 1.0f;
        default:             return 0.0f;
    }
}
}

namespace robot::chassis {

void ChassisMotor_Init()
{
    for (std::size_t i = 0; i < wheels.size(); ++i) {
        auto &wheel = wheels[i];
        wheel.motor.Init(&hfdcan1, Ids[i], DJI_Motor_Control_Method_OMEGA);
        wheel.last_rx = 0U;
        wheel.seen = false;
        auto &watch = g_chassis_wheels[i];
        watch.actual_rpm = 0.0f;
        watch.target_rpm = 0.0f;
        watch.output_current_raw = 0;
        watch.feedback_current_raw = 0;
        watch.online = false;
    }
}

void ChassisMotor_OnFeedback(Struct_CAN_Rx_Buffer &frame)
{
    const auto &header = frame.Header;
    constexpr uint32_t FirstFeedbackId = 0x201U;
    constexpr uint32_t LastFeedbackId = FirstFeedbackId + wheels.size() - 1U;
    constexpr uint16_t EncoderCountsPerRev = 8192U;

    if (header.IdType != FDCAN_STANDARD_ID ||
        header.RxFrameType != FDCAN_DATA_FRAME ||
        header.FDFormat != FDCAN_CLASSIC_CAN ||
        header.DataLength != FDCAN_DLC_BYTES_8 ||
        header.Identifier < FirstFeedbackId ||
        header.Identifier > LastFeedbackId) {
        return;
    }

    const auto encoder = static_cast<uint16_t>(
        (static_cast<uint16_t>(frame.Data[0]) << 8U) | frame.Data[1]);
    if (encoder >= EncoderCountsPerRev) {
        return;
    }

    auto &wheel = wheels[header.Identifier - FirstFeedbackId];
    wheel.motor.CAN_RxCpltCallback(frame.Data);
    wheel.last_rx = HAL_GetTick();
    wheel.seen = true;
}

bool ChassisMotor_FeedbackReady(uint32_t now)
{
    // 逐轮更新，避免第一个离线轮阻止其余轮的状态刷新。
    bool all_online = true;
    for (std::size_t i = 0; i < wheels.size(); ++i) {
        auto &wheel = wheels[i];
        const bool online = wheel.seen && now - wheel.last_rx < FeedbackTimeoutMs;
        auto &watch = g_chassis_wheels[i];
        watch.online = online;
        watch.actual_rpm = online ? Direction[i] * wheel.motor.Get_Now_Omega() * RadSToRpm : 0.0f;
        watch.feedback_current_raw = online ? static_cast<int16_t>(wheel.motor.Get_Now_Torque()) : 0;
        all_online &= online;
    }
    return all_online;
}

HAL_StatusTypeDef ChassisMotor_Step(const WheelSpeeds &targets, bool enabled)
{
    constexpr WheelPidConfig gains{};
    constexpr float CurrentLimit = 2500.0f;        // 示例，C620 原始指令
    constexpr float IntegralOutputLimit = 250.0f;  // 示例，I 项输出上限
    static bool was_enabled = false;

    std::array<uint8_t, 8> payload{};// 禁能时四个槽位均为零
    std::array<int16_t, 4> commands{};
    bool valid = true;
    if (enabled) {
        for (std::size_t i = 0; i < wheels.size(); ++i) {
            auto &motor = wheels[i].motor;
            auto &pid = motor.PID_Omega;
            
            if (!was_enabled) {
                pid = Class_PID{};  // 重新使能时清掉积分和历史状态
                pid.Init(gains.kp, gains.ki, gains.kd, 0.0f, IntegralOutputLimit,
                         CurrentLimit, 0.001f);
            }

            pid.Set_Target(targets[i]);
            pid.Set_Now(Direction[i] * motor.Get_Now_Omega());
            pid.TIM_Adjust_PeriodElapsedCallback();

            const float current = Direction[i] * pid.Get_Out();
            if (!std::isfinite(current) || std::fabs(current) > CurrentLimit) {
                payload.fill(0);
                valid = false;
                break;
            }

            commands[i] = static_cast<int16_t>(current);
            const auto raw = static_cast<uint16_t>(commands[i]);
            payload[2 * i] = static_cast<uint8_t>(raw >> 8);
            payload[2 * i + 1] = static_cast<uint8_t>(raw);
        }
    }

    const auto status = CAN_Send_Data(&hfdcan1, 0x200U,
                                      payload.data(), payload.size());
    was_enabled = enabled && valid && status == HAL_OK;
    for (std::size_t i = 0; i < wheels.size(); ++i) {
        auto &watch = g_chassis_wheels[i];
        watch.target_rpm = was_enabled ? targets[i] * RadSToRpm : 0.0f;
        watch.output_current_raw = was_enabled ? commands[i] : 0;
    }
    return valid ? status : HAL_ERROR;
}
  
   
bool ChassisController::calculateTargets(const ChassisVelCmd& command,
                                         WheelSpeeds& targets) const noexcept 
{
    targets.fill(0.0f);
    if (config_.type != ChassisType::Mecanum ||
        !std::isfinite(config_.wheel_radius_m) ||
        config_.wheel_radius_m <= 0.0f ||
        !std::isfinite(config_.max_wheel_vel_rad_s) ||
        config_.max_wheel_vel_rad_s <= 0.0f ||
        !std::isfinite(config_.half_wheel_base_m) ||
        config_.half_wheel_base_m < 0.0f ||
        !std::isfinite(config_.half_wheel_track_m) ||
        config_.half_wheel_track_m < 0.0f ||
        !std::isfinite(command.vx_m_s) ||
        !std::isfinite(command.vy_m_s) ||
        !std::isfinite(command.omega_rad_s)) {

        return false;
    }

    const float vx = command.vx_m_s;
    const float vy = command.vy_m_s;
    const float turn = (config_.half_wheel_base_m + config_.half_wheel_track_m)
                     * command.omega_rad_s;//半轴距加半轮距再乘以Omega
    const float radius = config_.wheel_radius_m;//车轮半径
    //turn: 底盘旋转运动对车轮产生的等效线速度贡献
    WheelSpeeds wheel_speeds{
        (vx - vy - turn) / radius,
        (vx + vy + turn) / radius,
        (vx + vy - turn) / radius,
        (vx - vy + turn) / radius
    };

    float peak = config_.max_wheel_vel_rad_s;
    for (const float speed : wheel_speeds) {
        //isfinite:返回值是 bool：true：是有限数。false：是非有限数。
        if (!std::isfinite(speed)) {
            return false;
        }
        peak = std::max(peak, std::fabs(speed));
    }

    const float scale = config_.max_wheel_vel_rad_s / peak;//统一缩放系数
    for (std::size_t i = 0; i < targets.size(); ++i) {
        targets[i] = wheel_speeds[i] * scale;
    }
    return true;
}

// 相对模式直接混合归一化摇杆量，先限制合成峰值，再按档位缩放。
static bool relativeTargets(float forward, float left, float yaw, float limit_rpm,
                            WheelSpeeds &targets) noexcept
{
    if (!std::isfinite(limit_rpm) || limit_rpm <= 0.0f) {
        return false;
    }
    WheelSpeeds mix{
        forward - left - yaw, forward + left + yaw,
        forward + left - yaw, forward - left + yaw
    };
    float peak = 1.0f;
    for (float value : mix) {
        if (!std::isfinite(value)) {
            return false;
        }
        peak = std::max(peak, std::fabs(value));
    }
    const float factor = limit_rpm * RPM_TO_RADPS / peak;
    for (std::size_t i = 0; i < targets.size(); ++i) {
        targets[i] = mix[i] * factor;
    }
    return true;
}

HAL_StatusTypeDef ChassisController::process(
    uint32_t now_ms, const RC_State_t &rc, bool can1_ok) noexcept
{
    const bool missed_period =
        has_updated_ && (now_ms - last_update_ms_ > 2U);
    has_updated_ = true;
    last_update_ms_ = now_ms;

    const bool remote_ok = rc.link_valid && !rc.stopped;//使能
    // 遥控禁能或断开时仍刷新四轮反馈，便于静态调试。
    const bool feedback_ready = ChassisMotor_FeedbackReady(now_ms);
    const bool healthy = remote_ok && can1_ok && !missed_period && feedback_ready;
    const uint16_t gear = rc.sliders[1];
    const float scale = remote_ok && rc.enabled ? gearScale(gear) : 0.0f;

    // axes[0] 留给现有 GM6020。以下轴映射和速度上限为示例。
    // rc-tune 右推为正，车体坐标系以向左为正，横移轴需要取反。
    const float forward = stick(rc.axes[3]);
    const float left = -stick(rc.axes[1]);
    const float yaw = stick(rc.axes[2]);
    const bool centered = forward == 0.0f && left == 0.0f && yaw == 0.0f;
    // 相对模式下保留兼容的遥控请求显示，实际轮速目标由摇杆直接混合。
    const ChassisVelCmd command{
        0.3f * scale * forward,  // vx，前后，m/s
        0.3f * scale * left,     // vy，横移，m/s
        1.0f * scale * yaw       // omega，旋转，rad/s
    };
    g_chassis_request.vx_m_s = command.vx_m_s;
    g_chassis_request.vy_m_s = command.vy_m_s;
    g_chassis_request.omega_rad_s = command.omega_rad_s;

    if (!healthy) {
        drive_state_ = DriveState::Locked;
    } else if (!rc.enabled || gear == 0U) {
        // 通信和反馈都正常时，收到禁能帧后才允许下次使能。
        // rc-tune 关闭总使能只发停止帧，因此也用滑块 2 的零档单独禁能底盘。
        drive_state_ = centered ? DriveState::Ready : DriveState::Locked;
    } else if (scale == 0.0f) {
        drive_state_ = DriveState::Locked;
    } else if (drive_state_ == DriveState::Ready) {
        // 进入行驶档时摇杆仍需回中，避免带杆启动。
        drive_state_ = centered ? DriveState::Active : DriveState::Locked;
    }

    WheelSpeeds targets{};
    if (drive_state_ == DriveState::Active) {
        const bool valid = config_.type == ChassisType::MecanumRelative
            ? relativeTargets(forward, left, yaw, scale * config_.relative_limit_rpm, targets)
            : calculateTargets(command, targets);
        if (!valid) {
            drive_state_ = DriveState::Locked;
        }
    }
    const auto status = ChassisMotor_Step(targets, drive_state_ == DriveState::Active);
    if (status != HAL_OK) {
        drive_state_ = DriveState::Locked;
    }
    g_chassis_enabled = drive_state_ == DriveState::Active;
    return status;
}
}
