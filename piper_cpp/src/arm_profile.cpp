#include "piper_cpp/arm_profile.h"

#include <algorithm>
#include <cctype>
#include <regex>
#include <stdexcept>

namespace piper_cpp
{

namespace
{

constexpr double kDeg = 3.14159265358979323846 / 180.0;

std::string normalise(std::string_view name)
{
    std::string out;
    out.reserve(name.size());
    for (char c : name)
        out.push_back(c == '-' ? '_' : static_cast<char>(std::tolower(static_cast<unsigned char>(c))));
    return out;
}

using Range = ArmProfile::Range;
using PerJoint = ArmProfile::PerJoint;

// Joint limits. Piper keeps piper_cpp's long-standing defaults (narrower than pyAgxArm's on
// J6); PiPER-X takes pyAgxArm's ROBOT_JOINT_LIMIT_PRESET_RAD["piper_x"], which matches the
// official agx_arm_urdf piper_x URDF.
constexpr std::array<Range, 6> kPiperLimits{{
    {-2.6179, 2.6179},
    {0.0, 3.14},
    {-2.967, 0.0},
    {-1.745, 1.745},
    {-1.22, 1.22},
    {-2.09439, 2.09439},
}};
constexpr std::array<Range, 6> kPiperXLimits{{
    {-2.617994, 2.617994},
    {0.0, 3.141593},
    {-2.967060, 0.0},
    {-1.553344, 1.553344},
    {-1.553344, 1.553344},
    {-2.967060, 2.967060},
}};

// pyAgxArm/api/constants.py ROBOT_JOINT_TORQUE_{K,B,C}.
constexpr PerJoint kPiperK{1.18125, 1.18125, 1.18125, 0.9576, 0.9576, 0.9576};
constexpr PerJoint kPiperB{4.0, 4.0, 4.0, 1.0, 1.0, 1.0};
constexpr PerJoint kPiperC{1.0, 1.0, 1.0, 0.813252, 0.813252, 0.813252};
constexpr PerJoint kPiperXK{1.18125, 1.65375, 1.18125, 0.9576, 0.9576, 0.9576};
constexpr PerJoint kPiperXB{4.0, 2.5, 4.0, 1.2, 0.8, 1.0};
constexpr PerJoint kPiperXC{1.0, 1.0, 1.0, 1.0723, 1.016565, 0.813252};

constexpr PerJoint kNoFlip{1, 1, 1, 1, 1, 1};

} // namespace

std::optional<ArmModel> parseArmModel(std::string_view name)
{
    const std::string n = normalise(name);
    if (n == "piper")
        return ArmModel::Piper;
    if (n == "piper_x" || n == "piperx")
        return ArmModel::PiperX;
    return std::nullopt;
}

std::string toString(ArmModel model)
{
    switch (model)
    {
    case ArmModel::Piper:
        return "piper";
    case ArmModel::PiperX:
        return "piper_x";
    }
    return "unknown";
}

std::optional<FirmwareVersion> FirmwareVersion::parse(std::string_view text)
{
    static const std::regex re(R"(S-V(\d+)\.(\d+)-(\d+))");
    std::match_results<std::string_view::const_iterator> m;
    if (!std::regex_search(text.begin(), text.end(), m, re))
        return std::nullopt;
    try
    {
        return FirmwareVersion{std::stoi(m[1].str()), std::stoi(m[2].str()), std::stoi(m[3].str())};
    }
    catch (const std::out_of_range &)
    {
        return std::nullopt;
    }
}

std::string FirmwareVersion::toString() const
{
    return "S-V" + std::to_string(major) + "." + std::to_string(minor) + "-" + std::to_string(patch);
}

FirmwareProfile firmwareProfileFor(const FirmwareVersion &v)
{
    if (v >= FirmwareVersion{1, 8, 9})
        return FirmwareProfile::V189;
    if (v >= FirmwareVersion{1, 8, 8})
        return FirmwareProfile::V188;
    if (v >= FirmwareVersion{1, 8, 3})
        return FirmwareProfile::V183;
    return FirmwareProfile::Default;
}

std::string toString(FirmwareProfile profile)
{
    switch (profile)
    {
    case FirmwareProfile::Default:
        return "default";
    case FirmwareProfile::V183:
        return "v183";
    case FirmwareProfile::V188:
        return "v188";
    case FirmwareProfile::V189:
        return "v189";
    }
    return "unknown";
}

int protocolVersionFor(FirmwareProfile profile)
{
    return (profile == FirmwareProfile::V188 || profile == FirmwareProfile::V189) ? 3 : 2;
}

ArmProfile ArmProfile::make(ArmModel model, FirmwareProfile firmware)
{
    ArmProfile p;
    p.model = model;
    p.firmware = firmware;
    p.mit_sign = kNoFlip;
    p.cpv_position_sign = kNoFlip;
    switch (model)
    {
    case ArmModel::Piper:
        p.joint_limits_rad = kPiperLimits;
        p.gripper_range_m = {0.0, 0.07};
        p.torque_k = kPiperK;
        p.torque_b = kPiperB;
        p.torque_c = kPiperC;
        // drivers/piper/default/driver.py move_cpv_vel: "TODO: remove this after the bug is fixed".
        p.cpv_velocity_sign = {1, -1, -1, -1, -1, 1};
        break;
    case ArmModel::PiperX:
        p.joint_limits_rad = kPiperXLimits;
        p.gripper_range_m = {0.0, 0.1}; // needs the gripper stroke configured to 100 mm (0x47D)
        p.torque_k = kPiperXK;
        p.torque_b = kPiperXB;
        p.torque_c = kPiperXC;
        // drivers/piper_x/*/driver.py: CPV position J4/J5 and velocity J2/J3 on every firmware.
        p.cpv_position_sign = {1, 1, 1, -1, -1, 1};
        p.cpv_velocity_sign = {1, -1, -1, 1, 1, 1};
        // drivers/piper_x/versions/v188/driver.py: MIT J4/J5, "corrected in version S-V1.8-9".
        if (firmware == FirmwareProfile::V188)
            p.mit_sign = {1, 1, 1, -1, -1, 1};
        break;
    }
    return p;
}

double ArmProfile::effortFromCurrentMilliamp(size_t j, double current_ma) const
{
    return current_ma * 1e-3 * torque_k.at(j) * torque_b.at(j) * torque_c.at(j);
}

double ArmProfile::mitTorqueLimit(size_t j) const
{
    // drivers/piper/default (±8·b·c), versions/v183 (±8·c), versions/v188 and later (±16·c).
    switch (firmware)
    {
    case FirmwareProfile::Default:
        return 8.0 * torque_b.at(j) * torque_c.at(j);
    case FirmwareProfile::V183:
        return 8.0 * torque_c.at(j);
    case FirmwareProfile::V188:
    case FirmwareProfile::V189:
        return 16.0 * torque_c.at(j);
    }
    throw std::logic_error("unhandled firmware profile");
}

double ArmProfile::mitTorqueToWire(size_t j, double torque_nm) const
{
    const double lim = mitTorqueLimit(j);
    const double t = std::clamp(torque_nm, -lim, lim);
    if (firmware == FirmwareProfile::Default)
        return t / torque_b.at(j) / torque_c.at(j);
    return t / torque_c.at(j);
}

double ArmProfile::clampPosition(size_t j, double pos_rad) const
{
    const auto &lim = joint_limits_rad.at(j);
    return std::clamp(pos_rad, lim[0], lim[1]);
}

ArmProfile::MitWire ArmProfile::mitWire(
    size_t j, double pos_rad, double vel, double kp, double kd, double torque_nm
) const
{
    const double s = mit_sign.at(j);
    return MitWire{
        s * clampPosition(j, pos_rad), s * vel, kp, kd, s * mitTorqueToWire(j, torque_nm),
    };
}

double ArmProfile::cpvPositionWire(size_t j, double pos_rad) const
{
    return cpv_position_sign.at(j) * clampPosition(j, pos_rad);
}

} // namespace piper_cpp
