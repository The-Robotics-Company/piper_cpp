// End-to-end tests of PiperHardware against the protocol-level FakeArm over a socketpair: the
// real plugin, SDK and CAN encoding, with no hardware.
#include "piper_cpp_ros/piper_hardware_interface.hpp"

#include <gtest/gtest.h>
#include <sys/socket.h>

#include <chrono>
#include <map>
#include <thread>

#include "ament_index_cpp/get_package_share_directory.hpp"
#include "hardware_interface/component_parser.hpp"
#include "piper_cpp/std_can_interface.h"
#include "piper_cpp/testing/fake_arm.h"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/state.hpp"

using namespace std::chrono_literals;
using hardware_interface::return_type;
using piper_cpp::testing::FakeArm;
using piper_cpp_ros::DriveMode;
using piper_cpp_ros::PiperHardware;
using CallbackReturn = hardware_interface::CallbackReturn;

namespace
{

std::string urdf()
{
    std::string joints;
    for (int i = 1; i <= 6; ++i)
    {
        joints += "<joint name=\"joint" + std::to_string(i) +
                  "\"><command_interface name=\"position\"/><command_interface name=\"velocity\"/>"
                  "<command_interface name=\"effort\"/><command_interface name=\"kp\"/>"
                  "<command_interface name=\"kd\"/><state_interface name=\"position\"/>"
                  "<state_interface name=\"velocity\"/><state_interface name=\"effort\"/></joint>";
    }
    // The parser checks the joints exist, so give it a bare kinematic chain.
    std::string chain = "<link name=\"base\"/>";
    for (int i = 1; i <= 6; ++i)
    {
        const auto n = std::to_string(i);
        const auto parent = i == 1 ? std::string("base") : "l" + std::to_string(i - 1);
        chain += "<link name=\"l" + n + "\"/><joint name=\"joint" + n + "\" type=\"revolute\"><parent link=\"" +
                 parent + "\"/><child link=\"l" + n +
                 "\"/><axis xyz=\"0 0 1\"/><limit lower=\"-3\" upper=\"3\" effort=\"10\" velocity=\"3\"/></joint>";
    }
    chain += "<link name=\"g\"/><joint name=\"gripper\" type=\"prismatic\"><parent link=\"l6\"/><child "
             "link=\"g\"/><axis xyz=\"0 0 1\"/><limit lower=\"0\" upper=\"0.1\" effort=\"10\" velocity=\"1\"/></joint>";
    return R"(<?xml version="1.0"?><robot name="t">)" + chain + R"(<ros2_control name="arm" type="system"><hardware>
             <plugin>piper_cpp_ros/PiperHardware</plugin>
             <param name="arm_model">piper_x</param>
             <param name="max_cpv_velocity">2.0</param>
             </hardware>)" +
           joints + R"(<joint name="gripper"><command_interface name="position"/>
             <state_interface name="position"/><state_interface name="effort"/></joint>
             <gpio name="status"><state_interface name="arm_status"/><state_interface name="fault"/>
             <state_interface name="drive_mode"/></gpio></ros2_control></robot>)";
}

std::string piperXUrdf()
{
    const auto share = ament_index_cpp::get_package_share_directory("piper_x_description");
    const std::string cmd = "xacro " + share + "/urdf/piper_x.urdf.xacro";
    std::unique_ptr<FILE, int (*)(FILE*)> pipe(popen(cmd.c_str(), "r"), pclose);
    std::string out;
    char buf[4096];
    while (size_t n = fread(buf, 1, sizeof(buf), pipe.get()))
        out.append(buf, n);
    return out;
}

/// One plugin instance wired to a FakeArm per transport the plugin opens.
class HardwareTest : public ::testing::Test
{
protected:
    virtual std::string description() { return urdf(); }

    void SetUp() override
    {
        PiperHardware::setTransportFactoryForTesting(
            [this]
            {
                int sv[2];
                if (socketpair(AF_UNIX, SOCK_SEQPACKET, 0, sv) != 0)
                    throw std::runtime_error("socketpair");
                fds_.push_back(sv[1]);
                arms_.push_back(std::make_unique<FakeArm>(sv[1], options_));
                return std::make_unique<piper_cpp::StdCanInterface>(sv[0]);
            }
        );
        hardware_interface::HardwareComponentInterfaceParams params;
        params.hardware_info = hardware_interface::parse_control_resources_from_urdf(description()).at(0);
        ASSERT_EQ(hw_.on_init(params), CallbackReturn::SUCCESS);
        for (auto& s : hw_.export_state_interfaces())
            states_.emplace(s.get_name(), std::move(s));
        for (auto& c : hw_.export_command_interfaces())
            commands_.emplace(c.get_name(), std::move(c));
    }

    void TearDown() override
    {
        hw_.on_cleanup(rclcpp_lifecycle::State());
        PiperHardware::setTransportFactoryForTesting(nullptr);
        arms_.clear();
        for (int fd : fds_)
            ::close(fd);
    }

    FakeArm& arm() { return *arms_.back(); }

    void configureAndActivate()
    {
        ASSERT_EQ(hw_.on_configure(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
        ASSERT_EQ(hw_.on_activate(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
    }

    /// Run the control loop at 200 Hz for `duration`; returns the first non-OK result.
    return_type spin(std::chrono::milliseconds duration)
    {
        const auto period = rclcpp::Duration(5ms);
        const auto end = std::chrono::steady_clock::now() + duration;
        while (std::chrono::steady_clock::now() < end)
        {
            if (auto r = hw_.read(rclcpp::Time(), period); r != return_type::OK)
                return r;
            if (auto r = hw_.write(rclcpp::Time(), period); r != return_type::OK)
                return r;
            std::this_thread::sleep_for(5ms);
        }
        return return_type::OK;
    }

    return_type claim(const std::vector<std::string>& ifaces, const std::vector<std::string>& release = {})
    {
        std::vector<std::string> start, stop;
        for (int i = 1; i <= 6; ++i)
        {
            for (const auto& f : ifaces)
                start.push_back("joint" + std::to_string(i) + "/" + f);
            for (const auto& f : release)
                stop.push_back("joint" + std::to_string(i) + "/" + f);
        }
        if (auto r = hw_.prepare_command_mode_switch(start, stop); r != return_type::OK)
            return r;
        return hw_.perform_command_mode_switch(start, stop);
    }

    void command(const std::string& name, double v) { ASSERT_TRUE(commands_.at(name).set_value(v, true)); }
    double state(const std::string& name) { return states_.at(name).get_optional<double>().value(); }

    FakeArm::Options options_;
    PiperHardware hw_;
    std::vector<int> fds_;
    std::vector<std::unique_ptr<FakeArm>> arms_;
    std::map<std::string, hardware_interface::StateInterface> states_;
    std::map<std::string, hardware_interface::CommandInterface> commands_;
};

} // namespace

TEST_F(HardwareTest, ConfiguresFromTheDetectedFirmware)
{
    ASSERT_EQ(hw_.on_configure(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
    EXPECT_EQ(hw_.profile().firmware, piper_cpp::FirmwareProfile::V189);
    EXPECT_EQ(hw_.profile().protocolVersion(), 3);
}

TEST_F(HardwareTest, ActivationRaisesZeroCpvBudgets)
{
    configureAndActivate();
    // The fake's CPV velocity budget starts at 0 and, like the real drive, only takes a write
    // while enabled; activation must have raised it.
    for (size_t j = 0; j < 6; ++j)
        EXPECT_EQ(arm().contourVelocity(j), 3000);
}

TEST_F(HardwareTest, ActivationEnablesJointsAndHoldsThePose)
{
    configureAndActivate();
    for (size_t j = 0; j < 6; ++j)
        EXPECT_TRUE(arm().enabled(j));
    EXPECT_EQ(arm().moveMode(), 0x05); // CPV
    const auto before = arm().position();
    ASSERT_EQ(spin(300ms), return_type::OK);
    const auto after = arm().position();
    for (size_t j = 0; j < 6; ++j)
        EXPECT_NEAR(after[j], before[j], 1e-3) << "joint " << j + 1;
    EXPECT_NEAR(state("joint2/position"), before[1], 1e-3);
    EXPECT_EQ(hw_.driveMode(), DriveMode::Hold);
}

TEST_F(HardwareTest, CpvPositionReachesTargetsWithTheRightSign)
{
    configureAndActivate();
    ASSERT_EQ(spin(50ms), return_type::OK);
    ASSERT_EQ(claim({"position"}), return_type::OK);
    EXPECT_EQ(hw_.driveMode(), DriveMode::Cpv);
    // J4 and J5 are the joints the PiPER-X firmware wants flipped in CPV.
    command("joint4/position", 0.3);
    command("joint5/position", -0.2);
    command("joint1/position", 0.1);
    ASSERT_EQ(spin(800ms), return_type::OK);
    const auto p = arm().position();
    EXPECT_NEAR(p[3], 0.3, 2e-3);
    EXPECT_NEAR(p[4], -0.2, 2e-3);
    EXPECT_NEAR(p[0], 0.1, 2e-3);
    EXPECT_NEAR(state("joint4/position"), 0.3, 5e-3);
}

TEST_F(HardwareTest, CpvTargetsAreRateLimitedAndClampedToLimits)
{
    configureAndActivate();
    ASSERT_EQ(claim({"position"}), return_type::OK);
    command("joint1/position", 2.5);
    ASSERT_EQ(hw_.write(rclcpp::Time(), rclcpp::Duration(5ms)), return_type::OK);
    std::this_thread::sleep_for(20ms);
    EXPECT_LE(arm().target()[0], 2.0 * 0.005 + 1e-3) << "one tick moves the target at most max_cpv_velocity*dt";
    command("joint4/position", 5.0); // beyond the PiPER-X J4 limit of 1.553 rad
    ASSERT_EQ(spin(1500ms), return_type::OK);
    EXPECT_NEAR(arm().target()[3], 1.553344, 2e-3);
}

TEST_F(HardwareTest, MitModeFollowsEffortClaims)
{
    configureAndActivate();
    ASSERT_EQ(spin(50ms), return_type::OK);
    ASSERT_EQ(claim({"position", "effort"}), return_type::OK);
    EXPECT_EQ(hw_.driveMode(), DriveMode::Mit);
    command("joint2/effort", 3.0);
    ASSERT_EQ(spin(100ms), return_type::OK);
    EXPECT_EQ(arm().moveMode(), 0x04); // MOVE M
    EXPECT_EQ(arm().mitModeByte(), 0xAD);
    const auto mit = arm().lastMit(1);
    EXPECT_NEAR(mit[0], 10.0, 0.2);  // default kp
    EXPECT_NEAR(mit[2], 3.0, 0.02);  // torque (c = 1 on J2)
    EXPECT_DOUBLE_EQ(state("status/drive_mode"), static_cast<double>(DriveMode::Mit));
}

TEST_F(HardwareTest, MitTargetIsBoundedAroundTheMeasuredPose)
{
    configureAndActivate();
    ASSERT_EQ(spin(50ms), return_type::OK);
    const double q = state("joint1/position");
    ASSERT_EQ(claim({"position", "velocity"}), return_type::OK);
    command("joint1/position", q + 2.0);
    ASSERT_EQ(hw_.write(rclcpp::Time(), rclcpp::Duration(5ms)), return_type::OK);
    std::this_thread::sleep_for(20ms);
    EXPECT_NEAR(arm().target()[0], q + 0.35, 2e-3);
}

TEST_F(HardwareTest, RejectsUnsupportedClaims)
{
    configureAndActivate();
    EXPECT_EQ(claim({"velocity"}), return_type::ERROR);
    EXPECT_EQ(hw_.driveMode(), DriveMode::Hold);
}

TEST_F(HardwareTest, ArmFaultStopsTheLoop)
{
    configureAndActivate();
    ASSERT_EQ(spin(50ms), return_type::OK);
    arm().setArmStatus(0x07); // collision
    EXPECT_EQ(spin(200ms), return_type::ERROR);
    EXPECT_DOUBLE_EQ(state("status/fault"), 1.0);
}

TEST_F(HardwareTest, StaleFeedbackStopsTheLoop)
{
    configureAndActivate();
    ASSERT_EQ(spin(50ms), return_type::OK);
    arm().setFeedbackEnabled(false);
    EXPECT_EQ(spin(500ms), return_type::ERROR);
}

TEST_F(HardwareTest, RefusesToActivateWithALatchedFault)
{
    ASSERT_EQ(hw_.on_configure(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
    arm().setArmStatus(0x01); // e-stop
    std::this_thread::sleep_for(50ms);
    EXPECT_EQ(hw_.on_activate(rclcpp_lifecycle::State()), CallbackReturn::ERROR);
}

TEST_F(HardwareTest, GripperFollowsItsCommand)
{
    configureAndActivate();
    command("gripper/position", 0.08);
    ASSERT_EQ(spin(100ms), return_type::OK);
    EXPECT_NEAR(arm().gripperWidth(), 0.08, 1e-6);
    command("gripper/position", 0.5); // clamped to the 0.1 m stroke
    ASSERT_EQ(spin(100ms), return_type::OK);
    EXPECT_NEAR(arm().gripperWidth(), 0.1, 1e-6);
}

/// The real PiPER-X description: joint names, limits, gravity model.
class PiperXDescriptionTest : public HardwareTest
{
protected:
    std::string description() override { return piperXUrdf(); }
};

TEST_F(PiperXDescriptionTest, EffortOnlyMitCarriesGravity)
{
    configureAndActivate();
    ASSERT_EQ(spin(50ms), return_type::OK);
    const double g2 = state("joint2/gravity_effort");
    EXPECT_GT(std::fabs(g2), 0.2) << "the shoulder holds the arm at the fake's initial pose";
    std::vector<std::string> start;
    for (int i = 1; i <= 6; ++i)
        start.push_back("joint" + std::to_string(i) + "/effort");
    ASSERT_EQ(hw_.prepare_command_mode_switch(start, {}), return_type::OK);
    ASSERT_EQ(hw_.perform_command_mode_switch(start, {}), return_type::OK);
    command("joint2/effort", 0.5);
    ASSERT_EQ(spin(100ms), return_type::OK);
    const auto mit = arm().lastMit(1);
    EXPECT_NEAR(mit[0], 0.0, 1e-9) << "pure torque: kp = 0";
    EXPECT_NEAR(mit[1], 0.0, 2e-3) << "pure torque: kd = 0";
    // J2 of the PiPER-X has c = 1, so the wire torque is the joint torque (12-bit quantised).
    EXPECT_NEAR(mit[2], state("joint2/gravity_effort") + 0.5, 0.01);
}

TEST_F(HardwareTest, DeactivatingAwayFromRestKeepsTheDrivesHolding)
{
    configureAndActivate();
    ASSERT_EQ(spin(50ms), return_type::OK);
    ASSERT_EQ(hw_.on_deactivate(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
    std::this_thread::sleep_for(100ms);
    for (size_t j = 0; j < 6; ++j)
        EXPECT_TRUE(arm().enabled(j)) << "releasing in the air would drop the arm";
}

TEST_F(HardwareTest, DeactivatingAtRestReleasesTheDrivesAndActivationReEnables)
{
    configureAndActivate();
    ASSERT_EQ(claim({"position"}), return_type::OK);
    for (int i = 1; i <= 6; ++i)
        command("joint" + std::to_string(i) + "/position", 0.0);
    ASSERT_EQ(spin(1000ms), return_type::OK);
    ASSERT_EQ(hw_.on_deactivate(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
    std::this_thread::sleep_for(100ms);
    for (size_t j = 0; j < 6; ++j)
        EXPECT_FALSE(arm().enabled(j)) << "joint " << j + 1;
    ASSERT_EQ(hw_.on_activate(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
    for (size_t j = 0; j < 6; ++j)
        EXPECT_TRUE(arm().enabled(j));
}

TEST_F(HardwareTest, ConfigureReleasesDrivesLeftEnergisedAtRest)
{
    options_.initial_position = {0, 0, 0, 0, 0, 0};
    configureAndActivate();
    ASSERT_EQ(hw_.on_cleanup(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS); // a crash: drives stay on
    for (size_t j = 0; j < 6; ++j)
        ASSERT_TRUE(arm().enabled(j));
    ASSERT_EQ(hw_.on_configure(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
    std::this_thread::sleep_for(100ms);
    for (size_t j = 0; j < 6; ++j)
        EXPECT_FALSE(arm().enabled(j)) << "a fresh driver releases a resting arm";
}
