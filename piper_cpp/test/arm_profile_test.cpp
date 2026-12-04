#include "piper_cpp/arm_profile.h"

#include <gtest/gtest.h>

using namespace piper_cpp;

TEST(FirmwareVersion, ParsesTheTagAnywhereInText)
{
    const auto v = FirmwareVersion::parse("xxH-V1.2-1...S-V1.8-9\x01");
    ASSERT_TRUE(v);
    EXPECT_EQ(*v, (FirmwareVersion{1, 8, 9}));
    EXPECT_EQ(v->toString(), "S-V1.8-9");
    EXPECT_EQ(FirmwareVersion::parse("S-V1.10-12")->minor, 10);
    EXPECT_FALSE(FirmwareVersion::parse("H-V1.2-1"));
    EXPECT_FALSE(FirmwareVersion::parse("S-V1.8"));
}

TEST(FirmwareVersion, MapsToAgileXProfiles)
{
    // Boundaries from pyAgxArm/api/firmware.py.
    EXPECT_EQ(firmwareProfileFor({1, 8, 2}), FirmwareProfile::Default);
    EXPECT_EQ(firmwareProfileFor({1, 7, 9}), FirmwareProfile::Default);
    EXPECT_EQ(firmwareProfileFor({1, 8, 3}), FirmwareProfile::V183);
    EXPECT_EQ(firmwareProfileFor({1, 8, 7}), FirmwareProfile::V183);
    EXPECT_EQ(firmwareProfileFor({1, 8, 8}), FirmwareProfile::V188);
    EXPECT_EQ(firmwareProfileFor({1, 8, 9}), FirmwareProfile::V189);
    EXPECT_EQ(firmwareProfileFor({1, 9, 1}), FirmwareProfile::V189);
    EXPECT_EQ(protocolVersionFor(FirmwareProfile::V183), 2);
    EXPECT_EQ(protocolVersionFor(FirmwareProfile::V188), 3);
    EXPECT_EQ(protocolVersionFor(FirmwareProfile::V189), 3);
}

TEST(ArmModel, Parses)
{
    EXPECT_EQ(parseArmModel("piper_x"), ArmModel::PiperX);
    EXPECT_EQ(parseArmModel("PiPER-X"), ArmModel::PiperX);
    EXPECT_EQ(parseArmModel("piper"), ArmModel::Piper);
    EXPECT_FALSE(parseArmModel("nero"));
    EXPECT_EQ(toString(ArmModel::PiperX), "piper_x");
}

TEST(ArmProfile, PiperXSignRulesFollowFirmware)
{
    using P = ArmProfile::PerJoint;
    for (auto fw : {FirmwareProfile::Default, FirmwareProfile::V183, FirmwareProfile::V188, FirmwareProfile::V189})
    {
        const auto p = ArmProfile::make(ArmModel::PiperX, fw);
        // CPV position J4/J5 and velocity J2/J3 are flipped on every firmware.
        EXPECT_EQ(p.cpv_position_sign, (P{1, 1, 1, -1, -1, 1})) << toString(fw);
        EXPECT_EQ(p.cpv_velocity_sign, (P{1, -1, -1, 1, 1, 1})) << toString(fw);
        // MIT J4/J5 only on S-V1.8-8; S-V1.8-9 fixed it in firmware.
        if (fw == FirmwareProfile::V188)
            EXPECT_EQ(p.mit_sign, (P{1, 1, 1, -1, -1, 1}));
        else
            EXPECT_EQ(p.mit_sign, (P{1, 1, 1, 1, 1, 1})) << toString(fw);
    }
}

TEST(ArmProfile, PiperSignRules)
{
    using P = ArmProfile::PerJoint;
    const auto p = ArmProfile::make(ArmModel::Piper, FirmwareProfile::V189);
    EXPECT_EQ(p.cpv_position_sign, (P{1, 1, 1, 1, 1, 1}));
    EXPECT_EQ(p.cpv_velocity_sign, (P{1, -1, -1, -1, -1, 1}));
    EXPECT_EQ(p.mit_sign, (P{1, 1, 1, 1, 1, 1}));
}

TEST(ArmProfile, PiperXLimitsMatchTheOfficialUrdf)
{
    const auto p = ArmProfile::make(ArmModel::PiperX, FirmwareProfile::V189);
    EXPECT_NEAR(p.joint_limits_rad[3][0], -1.553343, 1e-5);
    EXPECT_NEAR(p.joint_limits_rad[4][1], 1.553343, 1e-5);
    EXPECT_NEAR(p.joint_limits_rad[5][1], 2.9670597, 1e-5);
    EXPECT_DOUBLE_EQ(p.gripper_range_m[1], 0.1);
}

TEST(ArmProfile, EffortIsCurrentTimesKbc)
{
    const auto p = ArmProfile::make(ArmModel::PiperX, FirmwareProfile::V189);
    // 1000 mA on J2: 1 A * 1.65375 * 2.5 * 1.0
    EXPECT_NEAR(p.effortFromCurrentMilliamp(1, 1000.0), 4.134375, 1e-9);
    // -500 mA on J4: -0.5 * 0.9576 * 1.2 * 1.0723
    EXPECT_NEAR(p.effortFromCurrentMilliamp(3, -500.0), -0.5 * 0.9576 * 1.2 * 1.0723, 1e-9);
}

TEST(ArmProfile, MitTorqueScalingPerFirmware)
{
    // pyAgxArm: default clamps ±8·b·c and sends t/(b·c); v183 ±8·c, t/c; v188+ ±16·c, t/c.
    const auto d = ArmProfile::make(ArmModel::PiperX, FirmwareProfile::Default);
    EXPECT_NEAR(d.mitTorqueLimit(0), 32.0, 1e-12);
    EXPECT_NEAR(d.mitTorqueToWire(0, 4.0), 1.0, 1e-12);
    EXPECT_NEAR(d.mitTorqueToWire(0, 100.0), 8.0, 1e-12);

    const auto v183 = ArmProfile::make(ArmModel::PiperX, FirmwareProfile::V183);
    EXPECT_NEAR(v183.mitTorqueLimit(3), 8.0 * 1.0723, 1e-12);
    EXPECT_NEAR(v183.mitTorqueToWire(3, 1.0723), 1.0, 1e-12);
    EXPECT_DOUBLE_EQ(v183.mitTorqueWireRange(), 8.0);

    const auto v189 = ArmProfile::make(ArmModel::PiperX, FirmwareProfile::V189);
    EXPECT_NEAR(v189.mitTorqueLimit(5), 16.0 * 0.813252, 1e-12);
    EXPECT_NEAR(v189.mitTorqueToWire(5, -100.0), -16.0, 1e-12);
    EXPECT_NEAR(v189.mitTorqueToWire(1, 3.0), 3.0, 1e-12);
    EXPECT_DOUBLE_EQ(v189.mitTorqueWireRange(), 16.0);
}
