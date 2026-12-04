#pragma once

#include <array>
#include <memory>
#include <string>
#include <vector>

namespace piper_cpp_ros
{

/// A point mass carried by the last arm link.
struct GravityPayload
{
    double mass = 0.0;                  ///< kg
    std::array<double, 3> com{0, 0, 0}; ///< m, in the frame of the last arm link
};

/// Gravity torques of the six arm joints from the robot's URDF (Pinocchio). Built once,
/// outside the control loop; `compute()` does not allocate.
///
/// Only masses and centres of mass matter for gravity, so the known inertia-tensor issue in the
/// PiPER-X URDF (agx_arm_urdf#3) does not affect it. Gripper finger joints stay at their
/// neutral position; a payload can be added as a point mass on the last arm link.
class GravityModel
{
public:
    using Payload = GravityPayload;

    /// @param urdf         full robot description (XML)
    /// @param arm_joints   the six arm joint names, base to tip
    /// @param gravity      gravity vector in the URDF root frame, m/s^2
    /// @throws std::runtime_error if the URDF cannot be parsed or a joint is missing
    GravityModel(
        const std::string& urdf, const std::array<std::string, 6>& arm_joints,
        const GravityPayload& payload = GravityPayload{},
        const std::array<double, 3>& gravity = {0.0, 0.0, -9.81}
    );
    ~GravityModel();
    GravityModel(GravityModel&&) noexcept;
    GravityModel& operator=(GravityModel&&) noexcept;

    /// Joint torques [N*m] that hold the arm at `q` against gravity.
    std::array<double, 6> compute(const std::array<double, 6>& q);

    /// Potential energy [J] at `q`, for tests.
    double potentialEnergy(const std::array<double, 6>& q);

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace piper_cpp_ros
