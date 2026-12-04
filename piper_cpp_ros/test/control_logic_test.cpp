#include "piper_cpp_ros/control_logic.hpp"

#include <gtest/gtest.h>

#include <cmath>

using namespace piper_cpp_ros;

namespace
{
JointClaims mk(bool position, bool velocity, bool effort, bool kp = false, bool kd = false)
{
    JointClaims c;
    c.position = position;
    c.velocity = velocity;
    c.effort = effort;
    c.kp = kp;
    c.kd = kd;
    return c;
}

std::array<JointClaims, 6> all(JointClaims c)
{
    std::array<JointClaims, 6> a;
    a.fill(c);
    return a;
}
} // namespace

TEST(DriveMode, FromClaims)
{
    EXPECT_EQ(driveModeFor(all({})), DriveMode::Hold);
    EXPECT_EQ(driveModeFor(all(mk(1, 0, 0))), DriveMode::Cpv);
    EXPECT_EQ(driveModeFor(all(mk(1, 1, 0))), DriveMode::Mit);
    EXPECT_EQ(driveModeFor(all(mk(1, 0, 1))), DriveMode::Mit);
    EXPECT_EQ(driveModeFor(all(mk(1, 1, 1))), DriveMode::Mit);
    EXPECT_EQ(driveModeFor(all(mk(1, 0, 0, 1, 1))), DriveMode::Mit);
    EXPECT_EQ(driveModeFor(all(mk(0, 0, 1))), DriveMode::Mit);
    EXPECT_EQ(driveModeFor(all(mk(0, 0, 1, 0, 1))), DriveMode::Mit);
}

TEST(DriveMode, RejectsUnsupported)
{
    EXPECT_FALSE(driveModeFor(all(mk(0, 1, 0))));
    EXPECT_FALSE(driveModeFor(all(mk(0, 0, 0, 1))));
    EXPECT_FALSE(driveModeFor(all(mk(0, 1, 1))));
    auto mixed = all(mk(1, 0, 0));
    mixed[3] = {};
    EXPECT_FALSE(driveModeFor(mixed)) << "every joint must carry the same claims";
}

TEST(Shaping, StepAndClamp)
{
    EXPECT_DOUBLE_EQ(stepTowards(0.0, 1.0, 0.1), 0.1);
    EXPECT_DOUBLE_EQ(stepTowards(0.0, -1.0, 0.1), -0.1);
    EXPECT_DOUBLE_EQ(stepTowards(0.0, 0.05, 0.1), 0.05);
    EXPECT_DOUBLE_EQ(clampAround(2.0, 1.0, 0.3), 1.3);
    EXPECT_DOUBLE_EQ(clampAround(0.9, 1.0, 0.3), 0.9);
    EXPECT_DOUBLE_EQ(orFallback(std::nan(""), 4.0), 4.0);
    EXPECT_DOUBLE_EQ(orFallback(2.0, 4.0), 2.0);
}

TEST(Faults, ArmStatus)
{
    using S = piper_cpp::ArmMsgFeedbackStatusEnum::ArmStatus;
    piper_cpp::ArmMsgFeedbackStatus st;
    st.arm_status = S::NORMAL;
    EXPECT_EQ(armStatusFault(st), nullptr);
    st.arm_status = S::TARGET_POS_EXCEEDS_LIMIT;
    EXPECT_EQ(armStatusFault(st), nullptr) << "a warning, not a fault";
    for (auto s : {S::EMERGENCY_STOP, S::COLLISION_OCCURRED, S::JOINT_COMMUNICATION_ERR, S::JOINT_STATUS_ERR})
    {
        st.arm_status = s;
        EXPECT_NE(armStatusFault(st), nullptr);
    }
}

TEST(Faults, Drive)
{
    piper_cpp::ArmMsgFeedbackLowSpd d;
    d.foc_status.fromCode(0x40); // enabled
    EXPECT_EQ(driveFault(d, true), nullptr);
    d.foc_status.fromCode(0x00);
    EXPECT_NE(driveFault(d, true), nullptr);
    EXPECT_EQ(driveFault(d, false), nullptr);
    d.foc_status.fromCode(0x40 | 0x04); // over current
    EXPECT_NE(driveFault(d, false), nullptr);
    d.foc_status.fromCode(0x40 | 0x80); // stall alone is not a fault
    EXPECT_EQ(driveFault(d, true), nullptr);
}
