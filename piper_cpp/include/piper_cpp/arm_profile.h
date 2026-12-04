#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <string>
#include <string_view>

namespace piper_cpp
{

/// Arm hardware variant. The variants share the CAN protocol but differ in geometry, gearing
/// and in which commands the firmware expects sign-flipped.
enum class ArmModel : uint8_t
{
    Piper,
    PiperX,
};

/// Parse "piper" / "piper_x" (case-insensitive, '-' accepted for '_').
std::optional<ArmModel> parseArmModel(std::string_view name);
std::string toString(ArmModel model);

/// Firmware software version "S-V<major>.<minor>-<patch>", e.g. S-V1.8-9.
struct FirmwareVersion
{
    int major{0};
    int minor{0};
    int patch{0};

    /// Find and parse "S-V<major>.<minor>-<patch>" anywhere in `text`.
    static std::optional<FirmwareVersion> parse(std::string_view text);
    std::string toString() const;

    friend bool operator<(const FirmwareVersion &a, const FirmwareVersion &b)
    {
        if (a.major != b.major)
            return a.major < b.major;
        if (a.minor != b.minor)
            return a.minor < b.minor;
        return a.patch < b.patch;
    }
    friend bool operator>=(const FirmwareVersion &a, const FirmwareVersion &b) { return !(a < b); }
    friend bool operator==(const FirmwareVersion &a, const FirmwareVersion &b)
    {
        return a.major == b.major && a.minor == b.minor && a.patch == b.patch;
    }
};

/// Firmware families with distinct wire behaviour, as AgileX's pyAgxArm groups them
/// (pyAgxArm/api/firmware.py).
enum class FirmwareProfile : uint8_t
{
    Default, ///< <= S-V1.8-2: MIT torque scaled by gear ratio b on the host.
    V183,    ///< S-V1.8-3 .. S-V1.8-7: firmware applies b; MIT torque 8 bit + CRC.
    V188,    ///< S-V1.8-8: protocol V3 (MOVE M = 0x06, MIT torque 12 bit, no CRC).
    V189,    ///< >= S-V1.8-9: as V188; PiPER-X MIT J4/J5 sign fixed in firmware.
};

FirmwareProfile firmwareProfileFor(const FirmwareVersion &version);
std::string toString(FirmwareProfile profile);

/// CAN protocol generation the firmware speaks: 3 for V188 and newer, else 2.
int protocolVersionFor(FirmwareProfile profile);

/// Everything model- and firmware-specific the host must apply between physical units and the
/// wire. Pure data plus arithmetic: no I/O, so it is unit-testable without an arm.
///
/// Sources: AgileX pyAgxArm (drivers/piper*, api/constants.py, docs/piper/firmware_reference.md).
struct ArmProfile
{
    using Range = std::array<double, 2>;
    using PerJoint = std::array<double, 6>;

    ArmModel model{ArmModel::Piper};
    FirmwareProfile firmware{FirmwareProfile::V189};

    std::array<Range, 6> joint_limits_rad{};
    Range gripper_range_m{};

    /// High-speed feedback torque coefficients: tau [N*m] = current [A] * k * b * c.
    PerJoint torque_k{};
    PerJoint torque_b{};
    PerJoint torque_c{};

    /// Multipliers (+1/-1) applied to commands before encoding. Feedback is never flipped.
    PerJoint cpv_position_sign{};
    PerJoint cpv_velocity_sign{};
    PerJoint mit_sign{}; ///< applies to MIT p_des, v_des and t_ff

    static ArmProfile make(ArmModel model, FirmwareProfile firmware);

    int protocolVersion() const { return protocolVersionFor(firmware); }

    /// Joint torque [N*m] from a high-speed feedback current in mA (0.001 A).
    double effortFromCurrentMilliamp(size_t joint, double current_ma) const;

    /// Largest joint torque [N*m] an MIT frame can carry for `joint`.
    double mitTorqueLimit(size_t joint) const;

    /// Map a desired joint torque [N*m] to the value to pack into the MIT frame's torque field
    /// (still in N*m, before quantisation): clamps to `mitTorqueLimit` and divides out the
    /// factors the firmware re-applies. Does not apply `mit_sign`.
    double mitTorqueToWire(size_t joint, double torque_nm) const;

    /// Wire range (+-) of the MIT torque field: 8 for protocol V2, 16 for V3.
    double mitTorqueWireRange() const { return protocolVersion() >= 3 ? 16.0 : 8.0; }

    /// Physical-unit inputs for `PiperInterfaceV2::controlJointMit` after this profile's rules.
    struct MitWire
    {
        double pos_rad, vel, kp, kd, torque;
    };

    /// Apply the MIT rules for `joint` (0-5): position clamped to the joint limits, torque
    /// scaled and clamped as the firmware expects, then the firmware's sign flip.
    MitWire mitWire(size_t joint, double pos_rad, double vel, double kp, double kd, double torque_nm) const;

    /// Value for `PiperInterfaceV2::controlJointCpvPosition`: clamped to the joint limits, then
    /// sign-flipped where the firmware needs it.
    double cpvPositionWire(size_t joint, double pos_rad) const;

    /// CPV velocity reference [rad/s] after the firmware's sign flip.
    double cpvVelocityWire(size_t joint, double vel) const { return vel * cpv_velocity_sign.at(joint); }

    /// Clamp a joint position to this model's limits.
    double clampPosition(size_t joint, double pos_rad) const;
};

} // namespace piper_cpp
