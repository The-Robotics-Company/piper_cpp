#include "piper_cpp_ros/control_logic.hpp"

#include <algorithm>
#include <cmath>

namespace piper_cpp_ros
{

const char* toString(DriveMode mode)
{
    switch (mode)
    {
    case DriveMode::Hold:
        return "hold";
    case DriveMode::Cpv:
        return "cpv";
    case DriveMode::Mit:
        return "mit";
    }
    return "unknown";
}

std::optional<DriveMode> driveModeFor(const std::array<JointClaims, 6>& claims)
{
    const JointClaims& c = claims[0];
    for (const auto& other : claims)
        if (!(other == c))
            return std::nullopt;
    if (!c.any())
        return DriveMode::Hold;
    if (c.position && !c.velocity && !c.effort && !c.kp && !c.kd)
        return DriveMode::Cpv;
    if (c.position && (c.velocity || c.effort || c.kp || c.kd))
        return DriveMode::Mit;
    if (c.effort && !c.velocity)
        return DriveMode::Mit;
    return std::nullopt; // velocity-only, or gains without a target
}

double stepTowards(double previous, double desired, double max_step)
{
    return previous + std::clamp(desired - previous, -max_step, max_step);
}

double clampAround(double desired, double measured, double max_error)
{
    return std::clamp(desired, measured - max_error, measured + max_error);
}

const char* armStatusFault(const piper_cpp::ArmMsgFeedbackStatus& status)
{
    using S = piper_cpp::ArmMsgFeedbackStatusEnum::ArmStatus;
    switch (status.arm_status)
    {
    case S::EMERGENCY_STOP:
        return "arm reports emergency stop";
    case S::JOINT_COMMUNICATION_ERR:
        return "arm reports joint communication error";
    case S::JOINT_BRAKE_NOT_RELEASED:
        return "arm reports joint brake not released";
    case S::COLLISION_OCCURRED:
        return "arm reports collision";
    case S::JOINT_STATUS_ERR:
        return "arm reports joint status error";
    case S::OTHER_ERR:
        return "arm reports an unspecified error";
    case S::MAIN_CONTROLLER_NTC_OVER_TEMPERATURE:
        return "arm controller over temperature";
    case S::RELEASE_RESISTOR_NTC_OVER_TEMPERATURE:
        return "arm brake resistor over temperature";
    default:
        return nullptr;
    }
}

const char* driveFault(const piper_cpp::ArmMsgFeedbackLowSpd& drive, bool require_enabled)
{
    const auto& f = drive.foc_status;
    if (f.voltage_too_low)
        return "drive supply voltage too low";
    if (f.motor_overheating)
        return "motor over temperature";
    if (f.driver_overcurrent)
        return "drive over current";
    if (f.driver_overheating)
        return "drive over temperature";
    if (f.collision_status)
        return "drive collision protection tripped";
    if (f.driver_error_status)
        return "drive error latched";
    if (require_enabled && !f.driver_enable_status)
        return "drive de-energised";
    return nullptr;
}

} // namespace piper_cpp_ros
