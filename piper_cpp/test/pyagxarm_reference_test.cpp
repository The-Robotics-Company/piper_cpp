// Differential tests of the PiPER-X command path against AgileX's pyAgxArm.
// sdk_reference/pyagxarm_reference_frames.h holds the frame pyAgxArm (pinned commit, see
// kPyAgxArmCommit) sends for move_mit / move_cpv_pos / move_cpv_vel on every joint under each
// Piper firmware profile, with its software joint limits enabled. Each case is replayed through
// this library: ArmProfile::make(PiperX, profile) for the model and firmware rules, then the
// interface of the profile's protocol class over a socketpair, and the frame read back from the
// peer is compared with pyAgxArm's (CAN ID, length, payload).
//
// Known, deliberate differences (asserted as invariants below rather than byte equality):
//  - MIT under protocol V2 (profiles default, v183): PiperParserV2 rounds each field to the
//    nearest code where pyAgxArm truncates (int()), so a field may be one code above pyAgxArm's.
//    Every field must be pyAgxArm's code or that code + 1, and the CRC nibble must be valid.
//  - CPV velocity: the caller converts rad/s to the 0.001 rad/s wire unit. This test uses
//    std::lround (halves away from zero); pyAgxArm uses Python's round() (halves to even).
//    They only differ on an exact .5 tie, by one unit.

#include "piper_cpp/arm_profile.h"
#include "piper_cpp/interface/piper_interface_v3.h"
#include "sdk_reference/pyagxarm_reference_frames.h"
#include "test_support.h"

#include <gtest/gtest.h>

#include <cmath>
#include <sstream>
#include <string>

using namespace piper_cpp;
using pyagxarm_reference::Kind;
using test_support::makeBus;
using test_support::receiveFrame;

namespace
{

// Sends are synchronous on the socketpair, so a second frame would already be queued.
constexpr auto kQuiet = std::chrono::milliseconds(1);

FirmwareProfile profileFromName(const std::string& name)
{
    if (name == "default")
        return FirmwareProfile::Default;
    if (name == "v183")
        return FirmwareProfile::V183;
    if (name == "v188")
        return FirmwareProfile::V188;
    if (name == "v189")
        return FirmwareProfile::V189;
    throw std::invalid_argument("unknown profile " + name);
}

std::string describe(const pyagxarm_reference::Case& c)
{
    static const char* kNames[] = {"move_mit", "move_cpv_pos", "move_cpv_vel"};
    std::ostringstream oss;
    oss.precision(17);
    oss << c.profile << " " << kNames[static_cast<int>(c.kind)] << "(" << c.joint;
    const int n = c.kind == Kind::Mit ? 5 : 1;
    for (int i = 0; i < n; ++i)
        oss << ", " << c.args[i];
    oss << ")";
    return oss.str();
}

std::string hex(const uint8_t* data, int n)
{
    std::ostringstream oss;
    for (int i = 0; i < n; ++i)
        oss << (i ? " " : "") << std::hex << (data[i] < 16 ? "0" : "") << int(data[i]);
    return oss.str();
}

/// The CPV velocity wire value as this test's caller computes it.
int32_t cpvSpeedWire(double wire_rad_s) { return static_cast<int32_t>(std::lround(wire_rad_s * 1000.0)); }

/// MIT fields unpacked from a frame: pos, vel, kp, kd, torque, and (V2 only) the CRC nibble.
struct MitFields
{
    int f[5];
    int crc;
};

MitFields unpackMit(const uint8_t* d, int protocol)
{
    MitFields m{};
    m.f[0] = (d[0] << 8) | d[1];
    m.f[1] = (d[2] << 4) | (d[3] >> 4);
    m.f[2] = ((d[3] & 0x0F) << 8) | d[4];
    m.f[3] = (d[5] << 4) | (d[6] >> 4);
    if (protocol >= 3)
    {
        m.f[4] = ((d[6] & 0x0F) << 8) | d[7];
        m.crc = -1;
    }
    else
    {
        m.f[4] = ((d[6] & 0x0F) << 4) | (d[7] >> 4);
        m.crc = d[7] & 0x0F;
    }
    return m;
}

/// Send `c` through this library and return the frame the peer receives.
template <typename Interface> std::optional<can_frame> sendThroughLibrary(const pyagxarm_reference::Case& c)
{
    auto bus = makeBus<Interface>();
    EXPECT_TRUE(bus.piper->connectPort(/*can_init=*/false, /*piper_init=*/false, /*start_threads=*/false));
    const auto profile = ArmProfile::make(ArmModel::PiperX, profileFromName(c.profile));
    const size_t j = static_cast<size_t>(c.joint - 1);
    const auto joint = static_cast<uint8_t>(c.joint);
    const double* a = c.args;
    bool sent = false;
    switch (c.kind)
    {
    case Kind::Mit:
    {
        const auto w = profile.mitWire(j, a[0], a[1], a[2], a[3], a[4]);
        sent = bus.piper->controlJointMit(joint, w.pos_rad, w.vel, w.kp, w.kd, w.torque);
        break;
    }
    case Kind::CpvPos:
        sent = bus.piper->controlJointCpvPosition(joint, profile.cpvPositionWire(j, a[0]));
        break;
    case Kind::CpvVel:
        sent = bus.piper->sendCpvParam(joint, 'w', CpvParamType::Speed, cpvSpeedWire(profile.cpvVelocityWire(j, a[0])));
        break;
    }
    EXPECT_TRUE(sent) << describe(c);
    auto tx = receiveFrame(bus.peer);
    EXPECT_FALSE(receiveFrame(bus.peer, kQuiet)) << describe(c) << ": more than one frame";
    return tx;
}

} // namespace

TEST(PyAgxArmReference, PiperXCommandsMatchPyAgxArm)
{
    int exact = 0, v2_mit_rounding = 0, cpv_vel_ties = 0;
    for (const auto& c : pyagxarm_reference::kCases)
    {
        const auto what = describe(c);
        const int protocol = protocolVersionFor(profileFromName(c.profile));
        const auto tx = protocol >= 3 ? sendThroughLibrary<PiperInterfaceV3>(c) : sendThroughLibrary<PiperInterfaceV2>(c);
        ASSERT_TRUE(tx) << what;
        const auto& g = c.frame;
        EXPECT_EQ(tx->can_id, g.can_id) << what;
        ASSERT_EQ(tx->can_dlc, g.dlc) << what;

        const std::string ours = hex(tx->data, g.dlc), theirs = hex(g.data, g.dlc);
        if (ours == theirs)
        {
            ++exact;
            continue;
        }
        const std::string diff = what + "\n  ours:     " + ours + "\n  pyAgxArm: " + theirs;

        if (c.kind == Kind::Mit && protocol < 3)
        {
            // Nearest vs truncate: each field at most one code above pyAgxArm's, CRC still valid.
            const auto o = unpackMit(tx->data, protocol), p = unpackMit(g.data, protocol);
            for (int i = 0; i < 5; ++i)
                EXPECT_TRUE(o.f[i] == p.f[i] || o.f[i] == p.f[i] + 1) << diff << "\n  field " << i;
            uint8_t crc = 0;
            for (int i = 0; i < 7; ++i)
                crc ^= tx->data[i];
            EXPECT_EQ(o.crc, crc & 0x0F) << diff;
            if (v2_mit_rounding++ == 0)
                std::cout << "first V2 MIT rounding difference: " << diff << "\n";
            continue;
        }
        if (c.kind == Kind::CpvVel)
        {
            // Only an exact .5 tie may differ, by one unit (lround vs Python's round-half-even).
            const auto profile = ArmProfile::make(ArmModel::PiperX, profileFromName(c.profile));
            const double scaled = profile.cpvVelocityWire(static_cast<size_t>(c.joint - 1), c.args[0]) * 1000.0;
            const bool tie = std::abs(scaled - std::trunc(scaled)) == 0.5;
            EXPECT_TRUE(tie) << diff;
            const auto value = [](const uint8_t* d)
            { return static_cast<int32_t>((uint32_t(d[3]) << 24) | (d[4] << 16) | (d[5] << 8) | d[6]); };
            EXPECT_EQ(value(tx->data), static_cast<int32_t>(std::nearbyint(scaled)) + (scaled > 0 ? 1 : -1)) << diff;
            EXPECT_EQ(value(g.data), static_cast<int32_t>(std::nearbyint(scaled))) << diff;
            EXPECT_EQ(hex(tx->data, 3), hex(g.data, 3)) << diff;
            if (cpv_vel_ties++ == 0)
                std::cout << "first CPV velocity tie: " << diff << "\n";
            continue;
        }
        ADD_FAILURE() << "frame differs from pyAgxArm: " << diff;
    }
    std::cout << "[pyAgxArm " << pyagxarm_reference::kPyAgxArmCommit << "] exact " << exact
              << ", V2 MIT rounding " << v2_mit_rounding << ", CPV velocity ties " << cpv_vel_ties << "\n";
}
