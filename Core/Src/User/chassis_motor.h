#pragma once

#include "alg_pid.h"
#include "h723/drv_can.h"
#include "remote_control.h"
#include <array>
#include <sys/types.h>

namespace robot::chassis{
using WheelSpeeds = std::array<float, 4U>;
 struct WheelPidConfig{
        double kp{1000.0};
        double ki{10.0};
        double kd{0.0};

        double max_torque_nm{3.0};
        double integral_limit{0.0};
    };


enum class ChassisType {
    Mecanum,
    MecanumRelative
};

struct ChassisConfig {
    ChassisType type{ChassisType::Mecanum};
    float wheel_radius_m{0.0f};
    float max_wheel_vel_rad_s{0.0f};
    float half_wheel_base_m{0.0f};
    float half_wheel_track_m{0.0f};
    float relative_limit_rpm{0.0f};
};

struct ChassisVelCmd {
    float vx_m_s{0.0f};
    float vy_m_s{0.0f};
    float omega_rad_s{0.0f};
};

class ChassisController {
public:
    explicit ChassisController(const ChassisConfig &config) noexcept : config_(config) {}

    // 轮序为左前、右前、左后、右后，输出单位 rad/s。
    bool calculateTargets(const ChassisVelCmd &command, WheelSpeeds &targets) const noexcept;

    //public
    HAL_StatusTypeDef process(uint32_t now_ms, const RC_State_t &rc,
                              bool can1_ok) noexcept;

private:
    // private
    bool has_updated_{false};
    enum class DriveState { Locked, Ready, Active };
    DriveState drive_state_{DriveState::Locked};
    uint32_t last_update_ms_{0};
    ChassisConfig config_;
};

void ChassisMotor_Init();
void ChassisMotor_OnFeedback(Struct_CAN_Rx_Buffer &frame);
bool ChassisMotor_FeedbackReady(uint32_t now);
HAL_StatusTypeDef ChassisMotor_Step(const WheelSpeeds &target, bool enabled);
}