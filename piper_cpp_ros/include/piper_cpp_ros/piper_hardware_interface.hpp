#pragma once

#include <array>
#include <atomic>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_component_interface_params.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "rclcpp/duration.hpp"
#include "rclcpp/macros.hpp"
#include "rclcpp/time.hpp"
#include "rclcpp_lifecycle/state.hpp"

#include "piper_cpp/arm_profile.h"
#include "piper_cpp/connect.h"
#include "piper_cpp_ros/control_logic.hpp"
#include "piper_cpp_ros/gravity_model.hpp"

namespace piper_cpp
{
class PiperInterfaceV2;
}

namespace piper_cpp_ros
{

/// ros2_control hardware interface for the AgileX PiPER and PiPER-X arms and their gripper.
///
/// The drive mode follows the command interfaces the active controllers claim (see
/// `driveModeFor`): position only streams CPV targets; adding velocity, effort, kp or kd (or
/// claiming effort alone) switches to MIT impedance. With no claim the arm holds its pose.
/// Model- and firmware-specific rules (sign flips, torque scaling, joint limits) come from
/// `piper_cpp::ArmProfile`; the firmware, and with it the protocol version, is detected at
/// configure time.
///
/// Hardware parameters (all optional except as noted):
///   can_interface          SocketCAN link, default can0
///   arm_model              piper | piper_x, default piper
///   default_kp/default_kd  six space-separated MIT gains used when kp/kd are not claimed
///   max_cpv_velocity       rad/s, CPV target rate limit (default 1.5)
///   max_position_error     rad, MIT target kept this close to the measured pose (default 0.35)
///   max_kp / max_kd        upper bounds on MIT gains (defaults 100 / 5)
///   feedback_timeout       s, joint feedback older than this while active is an error (0.1)
///   cpv_contour_velocity   rad/s written to drives whose CPV velocity budget is 0 (default 3.0)
///   mode_refresh_period    s, how often the mode frame (0x151) is re-sent (default 0.5)
///   gripper_max_effort     N*m grip effort limit, 0-5 (default 1.0)
///   gravity_compensation   add the URDF gravity torque to MIT commands (default true)
///   payload_mass           kg carried by the last arm link (default 0)
///   payload_com            "x y z" of the payload in the last arm link frame (default 0 0 0)
///   release_at_rest        on deactivation at the rest pose, disable the drives (default true)
///   rest_pose / rest_tolerance  six joint angles where the arm rests on its stops (default 0),
///                          and how close counts as there (default 0.08 rad)
///
/// Joints: six arm joints (motors 1-6 in declaration order), then optionally the gripper
/// (total jaw opening in metres). Arm command interfaces: any of position, velocity, effort,
/// kp, kd. In MIT mode the effort command is torque on top of gravity compensation, as on
/// arms whose controllers compensate gravity themselves. Arm state interfaces: position,
/// velocity, effort and gravity_effort (the compensation torque). A `<gpio>` may expose state interfaces arm_status, ctrl_mode, mode_feed, err_code,
/// fault, drive_mode and tx_dropped.
///
/// Lifecycle: activate enables the six joint drives and holds the current pose; deactivate
/// stops commanding and, at the rest pose only, releases the drives so an idle arm goes limp
/// instead of heating (anywhere else they keep holding: releasing would drop the arm); an error
/// stops commanding and closes the port.
class PiperHardware : public hardware_interface::SystemInterface
{
public:
    RCLCPP_SHARED_PTR_DEFINITIONS(PiperHardware)

    hardware_interface::CallbackReturn
        on_init(const hardware_interface::HardwareComponentInterfaceParams& params) override;
    hardware_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State& previous_state) override;
    hardware_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State& previous_state) override;
    hardware_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State& previous_state) override;
    hardware_interface::CallbackReturn on_cleanup(const rclcpp_lifecycle::State& previous_state) override;
    hardware_interface::CallbackReturn on_error(const rclcpp_lifecycle::State& previous_state) override;

    std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
    std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

    hardware_interface::return_type prepare_command_mode_switch(
        const std::vector<std::string>& start_interfaces, const std::vector<std::string>& stop_interfaces
    ) override;
    hardware_interface::return_type perform_command_mode_switch(
        const std::vector<std::string>& start_interfaces, const std::vector<std::string>& stop_interfaces
    ) override;

    hardware_interface::return_type read(const rclcpp::Time& time, const rclcpp::Duration& period) override;
    hardware_interface::return_type write(const rclcpp::Time& time, const rclcpp::Duration& period) override;

    /// Tests only: open the arm through this factory instead of `can_interface`.
    static void setTransportFactoryForTesting(piper_cpp::TransportFactory factory);

    DriveMode driveMode() const { return mode_; }
    const piper_cpp::ArmProfile& profile() const { return profile_; }

private:
    static constexpr std::size_t kArmJoints = 6;
    using PerJoint = std::array<double, kArmJoints>;

    /// Which arm joint an interface name ("<joint>/<iface>") belongs to, or -1.
    int jointIndex(const std::string& full_name, std::string& iface) const;
    bool sendModeFrame();
    hardware_interface::return_type failWrite(const char* what, double dt);
    /// Disable the drives if the arm is at the rest pose; returns whether it did.
    bool releaseIfAtRest(const char* when);

    // ---- configuration ----
    std::string can_interface_ = "can0";
    piper_cpp::ArmModel model_ = piper_cpp::ArmModel::Piper;
    PerJoint default_kp_{10, 10, 10, 10, 10, 10};
    PerJoint default_kd_{0.8, 0.8, 0.8, 0.8, 0.8, 0.8};
    double max_cpv_velocity_ = 1.5;
    double max_position_error_ = 0.35;
    double max_kp_ = 100.0;
    double max_kd_ = 5.0;
    double feedback_timeout_ = 0.1;
    double cpv_contour_velocity_ = 3.0;
    double mode_refresh_period_ = 0.5;
    double gripper_max_effort_nm_ = 1.0;
    bool with_gripper_ = false;
    bool gravity_compensation_ = true;
    bool release_at_rest_ = true;    ///< disable the drives when deactivated at the rest pose
    PerJoint rest_pose_{};           ///< rad; the arm rests on its stops here (PiPER-X: all zero)
    double rest_tolerance_ = 0.08;   ///< rad, per joint
    GravityPayload payload_;
    std::unique_ptr<GravityModel> gravity_model_;

    // ---- hardware ----
    std::unique_ptr<piper_cpp::PiperInterfaceV2> piper_;
    piper_cpp::ArmProfile profile_;
    std::array<std::array<double, 2>, 6> conn_profile_limits_{}; // vendor joint limits, before widening
    piper_cpp::FirmwareVersion firmware_;
    static piper_cpp::TransportFactory test_transport_factory_;

    // ---- state / command buffers ----
    PerJoint state_pos_{}, state_vel_{}, state_eff_{};
    PerJoint cmd_pos_{}, cmd_vel_{}, cmd_eff_{}, cmd_kp_{}, cmd_kd_{};
    PerJoint sent_pos_{}; ///< last CPV target sent, the base of the rate limit
    PerJoint gravity_{};  ///< gravity torque at the measured pose, N*m
    double gripper_state_pos_ = 0.0, gripper_state_eff_ = 0.0, gripper_cmd_pos_ = 0.0;
    double gripper_sent_pos_ = -1.0, gripper_since_send_ = 0.0;

    // GPIO status, as doubles for state interfaces.
    double gpio_arm_status_ = 0, gpio_ctrl_mode_ = 0, gpio_mode_feed_ = 0, gpio_err_code_ = 0;
    double gpio_fault_ = 0, gpio_drive_mode_ = 0, gpio_tx_dropped_ = 0;

    // ---- mode ----
    std::array<JointClaims, kArmJoints> claims_{};
    std::array<JointClaims, kArmJoints> pending_claims_{};
    DriveMode mode_ = DriveMode::Hold;
    DriveMode pending_mode_ = DriveMode::Hold;
    bool mode_dirty_ = true;
    bool first_cpv_frame_ = true;
    double since_mode_frame_ = 0.0;
    double tx_failure_time_ = 0.0;  ///< s of continuous send failures
    PerJoint cpv_last_wire_{};       ///< last CPV wire value sent per joint
    PerJoint cpv_since_send_{};      ///< s since that joint's last CPV frame
    std::array<double, kArmJoints> disabled_since_{}; ///< wall time a drive first read faulty, 0 = healthy
    static constexpr double kDisabledDebounce = 0.1;  ///< s a drive may read disabled before it is a fault
    static constexpr double kFaultDebounce = 0.075;   ///< s a drive fault must persist (a few status frames)

    std::atomic<bool> active_{false};
};

} // namespace piper_cpp_ros
