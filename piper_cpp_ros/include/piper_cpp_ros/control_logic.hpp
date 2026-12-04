#pragma once

// Pure decision logic of the hardware interface: which drive mode a set of claimed command
// interfaces means, how commands are shaped before they reach the arm, and which feedback is a
// fault. No ROS or CAN types beyond plain piper_cpp structs, so all of it is unit-tested.

#include <array>
#include <cstddef>
#include <optional>
#include <string>

#include "piper_cpp/types/feedback/arm_status.h"
#include "piper_cpp/types/feedback/motors.h"

namespace piper_cpp_ros
{

/// How the arm is driven.
enum class DriveMode
{
    Hold, ///< No controller claims the arm: CPV streaming of the pose held at the last switch.
    Cpv,  ///< Position only: streamed CPV targets (the drives' own position servo).
    Mit,  ///< Impedance: p, v, kp, kd and feed-forward torque per joint.
};

const char* toString(DriveMode mode);

/// Command interfaces a controller holds on one arm joint.
struct JointClaims
{
    bool position = false;
    bool velocity = false;
    bool effort = false;
    bool kp = false;
    bool kd = false;

    bool any() const { return position || velocity || effort || kp || kd; }
    bool operator==(const JointClaims& o) const
    {
        return position == o.position && velocity == o.velocity && effort == o.effort && kp == o.kp && kd == o.kd;
    }
};

/// The drive mode for the claims on all six arm joints, or nothing if the combination is not
/// supported. Every joint must carry the same claims (the firmware has one mode per arm).
///
///   none                               -> Hold
///   position                           -> Cpv
///   position + velocity and/or effort  -> Mit
///   effort                             -> Mit (pure torque, kp = kd = 0 unless claimed)
///   kp / kd                            -> only alongside an Mit combination
std::optional<DriveMode> driveModeFor(const std::array<JointClaims, 6>& claims);

/// Move `previous` towards `desired` by at most `max_step` (CPV rate limit).
double stepTowards(double previous, double desired, double max_step);

/// Keep `desired` within `max_error` of `measured` (bounds the MIT spring force).
double clampAround(double desired, double measured, double max_error);

/// A NaN command means "no command": fall back to `fallback`.
inline double orFallback(double value, double fallback) { return value == value ? value : fallback; }

/// Why the arm controller's status frame stops control, or nullptr if it does not. Warnings
/// that leave the arm under control (no IK solution, singularity, target beyond limit) are not
/// faults here.
const char* armStatusFault(const piper_cpp::ArmMsgFeedbackStatus& status);

/// Why a joint drive's low-speed status stops control, or nullptr. `require_enabled` treats a
/// de-energised drive as a fault (true while the interface is active).
const char* driveFault(const piper_cpp::ArmMsgFeedbackLowSpd& drive, bool require_enabled);

} // namespace piper_cpp_ros
