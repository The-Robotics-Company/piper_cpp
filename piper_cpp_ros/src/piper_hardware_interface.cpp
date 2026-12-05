#include "piper_cpp_ros/piper_hardware_interface.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <limits>
#include <sstream>
#include <thread>

#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/logging.hpp"

#include "piper_cpp/interface/piper_interface_v3.h"
#include "piper_cpp/types/control.h"
#include "piper_cpp_ros/command_conversion.hpp"

namespace piper_cpp_ros
{

namespace
{
constexpr auto kLogger = "PiperHardware";
constexpr const char* kKp = "kp";
constexpr const char* kKd = "kd";
constexpr double kMaxTxFailureTime = 0.2;  // s of continuous send failures before giving up
constexpr double kCpvKeepAlive = 0.1;       // s between re-sends of an unchanged CPV target
constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();

rclcpp::Logger logger() { return rclcpp::get_logger(kLogger); }

double wallNow()
{
    using namespace std::chrono;
    return duration<double>(system_clock::now().time_since_epoch()).count();
}

bool parseBool(const std::string& v, bool def)
{
    if (v == "true" || v == "True" || v == "1")
        return true;
    if (v == "false" || v == "False" || v == "0")
        return false;
    return def;
}

bool parseSix(std::string text, std::array<double, 6>& out)
{
    std::replace(text.begin(), text.end(), ',', ' ');  // "a b c ..." or "a,b,c,..." (launch arguments)
    std::istringstream in(text);
    std::array<double, 6> v{};
    for (auto& x : v)
        if (!(in >> x) || !std::isfinite(x))
            return false;
    std::string rest;
    if (in >> rest)
        return false;
    out = v;
    return true;
}

bool isArmCommand(const std::string& n)
{
    return n == hardware_interface::HW_IF_POSITION || n == hardware_interface::HW_IF_VELOCITY ||
           n == hardware_interface::HW_IF_EFFORT || n == kKp || n == kKd;
}
} // namespace

piper_cpp::TransportFactory PiperHardware::test_transport_factory_;

void PiperHardware::setTransportFactoryForTesting(piper_cpp::TransportFactory factory)
{
    test_transport_factory_ = std::move(factory);
}

// ---------------------------------------------------------------------------------------------
// init: parameters and joint declarations
// ---------------------------------------------------------------------------------------------

hardware_interface::CallbackReturn
    PiperHardware::on_init(const hardware_interface::HardwareComponentInterfaceParams& params)
{
    if (hardware_interface::SystemInterface::on_init(params) != hardware_interface::CallbackReturn::SUCCESS)
        return hardware_interface::CallbackReturn::ERROR;

    const auto param = [&](const std::string& key) -> std::optional<std::string>
    {
        auto it = info_.hardware_parameters.find(key);
        return it == info_.hardware_parameters.end() ? std::nullopt : std::optional<std::string>(it->second);
    };
    const auto number = [&](const std::string& key, double& out, double lo, double hi) -> bool
    {
        const auto v = param(key);
        if (!v)
            return true;
        try
        {
            const double d = std::stod(*v);
            if (!(d >= lo && d <= hi))
                throw std::out_of_range(key);
            out = d;
            return true;
        }
        catch (const std::exception&)
        {
            RCLCPP_ERROR(logger(), "Parameter %s='%s' must be a number in [%g, %g]", key.c_str(), v->c_str(), lo, hi);
            return false;
        }
    };

    can_interface_ = param("can_interface").value_or("can0");
    const std::string model = param("arm_model").value_or("piper");
    const auto parsed_model = piper_cpp::parseArmModel(model);
    if (!parsed_model)
    {
        RCLCPP_ERROR(logger(), "Unknown arm_model '%s' (piper or piper_x)", model.c_str());
        return hardware_interface::CallbackReturn::ERROR;
    }
    model_ = *parsed_model;

    for (const auto& [key, target] : {std::pair{"default_kp", &default_kp_}, std::pair{"default_kd", &default_kd_}})
    {
        if (const auto v = param(key); v && !parseSix(*v, *target))
        {
            RCLCPP_ERROR(logger(), "Parameter %s='%s' must be six numbers", key, v->c_str());
            return hardware_interface::CallbackReturn::ERROR;
        }
    }
    if (!number("max_cpv_velocity", max_cpv_velocity_, 0.01, 10.0) ||
        !number("max_position_error", max_position_error_, 0.01, 3.2) || !number("max_kp", max_kp_, 0.0, 500.0) ||
        !number("max_kd", max_kd_, 0.0, 5.0) || !number("feedback_timeout", feedback_timeout_, 0.01, 5.0) ||
        !number("cpv_contour_velocity", cpv_contour_velocity_, 0.1, 10.0) ||
        !number("mode_refresh_period", mode_refresh_period_, 0.01, 10.0) ||
        !number("gripper_max_effort", gripper_max_effort_nm_, 0.0, 5.0) ||
        !number("rest_tolerance", rest_tolerance_, 0.0, 0.5))
        return hardware_interface::CallbackReturn::ERROR;
    for (size_t j = 0; j < kArmJoints; ++j)
    {
        default_kp_[j] = std::clamp(default_kp_[j], 0.0, max_kp_);
        default_kd_[j] = std::clamp(default_kd_[j], 0.0, max_kd_);
    }
    gravity_compensation_ = parseBool(param("gravity_compensation").value_or("true"), true);
    if (!number("payload_mass", payload_.mass, 0.0, 5.0))
        return hardware_interface::CallbackReturn::ERROR;
    if (const auto v = param("payload_com"))
    {
        std::istringstream in(*v);
        if (!(in >> payload_.com[0] >> payload_.com[1] >> payload_.com[2]))
        {
            RCLCPP_ERROR(logger(), "payload_com='%s' must be three numbers", v->c_str());
            return hardware_interface::CallbackReturn::ERROR;
        }
    }
    release_at_rest_ = parseBool(param("release_at_rest").value_or("true"), true);
    if (const auto v = param("rest_pose"); v && !parseSix(*v, rest_pose_))
    {
        RCLCPP_ERROR(logger(), "rest_pose='%s' must be six numbers", v->c_str());
        return hardware_interface::CallbackReturn::ERROR;
    }
    if (param("protocol_version"))
        RCLCPP_WARN(logger(), "protocol_version is ignored: the protocol is chosen from the detected firmware");
    if (const auto v = param("go_to_zero_on_activate"); v && parseBool(*v, false))
        RCLCPP_WARN(logger(), "go_to_zero_on_activate is no longer supported: activation holds the current pose");

    const bool gripper_joint = info_.joints.size() == kArmJoints + 1;
    with_gripper_ = parseBool(param("with_gripper").value_or(gripper_joint ? "true" : "false"), gripper_joint);
    const std::size_t expected = kArmJoints + (with_gripper_ ? 1u : 0u);
    if (info_.joints.size() != expected)
    {
        RCLCPP_ERROR(
            logger(), "Expected %zu joints (6 arm joints%s), got %zu", expected, with_gripper_ ? " + gripper" : "",
            info_.joints.size()
        );
        return hardware_interface::CallbackReturn::ERROR;
    }

    for (std::size_t i = 0; i < kArmJoints; ++i)
    {
        const auto& joint = info_.joints[i];
        for (const auto& c : joint.command_interfaces)
        {
            if (!isArmCommand(c.name))
            {
                RCLCPP_ERROR(
                    logger(), "Joint '%s': unsupported command interface '%s' (position, velocity, effort, kp, kd)",
                    joint.name.c_str(), c.name.c_str()
                );
                return hardware_interface::CallbackReturn::ERROR;
            }
        }
        for (const auto& s : joint.state_interfaces)
        {
            if (s.name != hardware_interface::HW_IF_POSITION && s.name != hardware_interface::HW_IF_VELOCITY &&
                s.name != hardware_interface::HW_IF_EFFORT && s.name != "gravity_effort")
            {
                RCLCPP_ERROR(logger(), "Joint '%s': unsupported state interface '%s'", joint.name.c_str(), s.name.c_str());
                return hardware_interface::CallbackReturn::ERROR;
            }
        }
    }
    if (with_gripper_)
    {
        const auto& gj = info_.joints[kArmJoints];
        if (gj.command_interfaces.size() != 1 || gj.command_interfaces[0].name != hardware_interface::HW_IF_POSITION)
        {
            RCLCPP_ERROR(logger(), "Gripper joint '%s' needs exactly one command interface, position", gj.name.c_str());
            return hardware_interface::CallbackReturn::ERROR;
        }
    }

    cmd_pos_.fill(kNaN);
    cmd_vel_.fill(kNaN);
    cmd_eff_.fill(kNaN);
    cmd_kp_.fill(kNaN);
    cmd_kd_.fill(kNaN);
    gripper_cmd_pos_ = kNaN;

    if (gravity_compensation_)
    {
        std::array<std::string, kArmJoints> names;
        for (std::size_t i = 0; i < kArmJoints; ++i)
            names[i] = info_.joints[i].name;
        try
        {
            gravity_model_ = std::make_unique<GravityModel>(info_.original_xml, names, payload_);
        }
        catch (const std::exception& e)
        {
            RCLCPP_ERROR(
                logger(), "Gravity compensation needs a model of the arm (%s); set gravity_compensation:=false to "
                          "run without it", e.what()
            );
            return hardware_interface::CallbackReturn::ERROR;
        }
    }

    RCLCPP_INFO(
        logger(), "%s on %s, gripper=%s, gravity compensation=%s (payload %.2f kg), max_cpv_velocity=%.2f rad/s, "
        "max_position_error=%.2f rad",
        piper_cpp::toString(model_).c_str(), can_interface_.c_str(), with_gripper_ ? "yes" : "no",
        gravity_model_ ? "on" : "off", payload_.mass, max_cpv_velocity_, max_position_error_
    );
    return hardware_interface::CallbackReturn::SUCCESS;
}

// ---------------------------------------------------------------------------------------------
// configure / activate / deactivate / error / cleanup
// ---------------------------------------------------------------------------------------------

hardware_interface::CallbackReturn PiperHardware::on_configure(const rclcpp_lifecycle::State&)
{
    try
    {
        auto conn = test_transport_factory_ ? piper_cpp::connectPiper(test_transport_factory_, model_)
                                            : piper_cpp::connectPiper(can_interface_, model_);
        piper_ = std::move(conn.arm);
        profile_ = conn.profile;
        firmware_ = conn.firmware;
    }
    catch (const std::exception& e)
    {
        RCLCPP_ERROR(logger(), "Cannot open the arm on '%s': %s", can_interface_.c_str(), e.what());
        return hardware_interface::CallbackReturn::ERROR;
    }
    conn_profile_limits_ = profile_.joint_limits_rad;
    // The arm rests limp on its stops a few degrees outside the vendor limits (PiPER-X J2 >= 0,
    // J3 <= 0). Widen each limit just far enough to reach the rest pose, so an idle arm is set down
    // there before its drives are released instead of dropping the last degrees; never further.
    if (release_at_rest_)
        for (size_t j = 0; j < kArmJoints; ++j)
        {
            auto& lim = profile_.joint_limits_rad[j];
            if (rest_pose_[j] < lim[0] || rest_pose_[j] > lim[1])
                RCLCPP_INFO(logger(), "Joint %zu: limit [%.3f, %.3f] widened to include the rest pose %.3f", j + 1,
                            lim[0], lim[1], rest_pose_[j]);
            lim[0] = std::min(lim[0], rest_pose_[j]);
            lim[1] = std::max(lim[1], rest_pose_[j]);
        }
    if (!piper_->connectPort(/*can_init=*/false, /*piper_init=*/true, /*start_threads=*/true))
    {
        RCLCPP_ERROR(logger(), "Failed to open CAN port '%s'", can_interface_.c_str());
        piper_.reset();
        return hardware_interface::CallbackReturn::ERROR;
    }
    piper_->setNonBlockingSend(true); // write() must never stall on a full CAN queue

    // The firmware enforces its own angle limits (0x474) and refuses targets past them, so a
    // rest pose beyond the vendor range also needs the firmware limit moved: just past the rest
    // pose (~1.2 deg margin, 0.1 deg units), the other side and the speed left as they are.
    if (release_at_rest_)
    {
        const auto vendor = conn_profile_limits_;
        constexpr int16_t kLeave = 0x7FFF;
        const bool known = piper_->waitForMotorLimits();
        const auto fw = piper_->getArmAllMotorAngleLimitMaxSpd();
        for (size_t j = 0; j < kArmJoints; ++j)
        {
            const double rest_01deg = rest_pose_[j] * 1800.0 / M_PI;
            const bool below = rest_pose_[j] < vendor[j][0], above = rest_pose_[j] > vendor[j][1];
            if (!below && !above)
                continue;
            if (!known || !fw.is_valid)
            {
                RCLCPP_WARN(logger(), "Joint %zu: firmware limits unreadable; the rest pose may be out of reach", j + 1);
                continue;
            }
            const auto& cur = fw.value.motor[j];
            const auto lo = below ? static_cast<int16_t>(std::floor(rest_01deg) - 12) : kLeave;
            const auto hi = above ? static_cast<int16_t>(std::ceil(rest_01deg) + 12) : kLeave;
            if ((below && cur.min_angle_limit <= lo) || (above && cur.max_angle_limit >= hi))
                continue; // already wide enough
            piper_->setMotorAngleLimitsMaxSpeed(static_cast<piper_cpp::MotorIndex>(j + 1), hi, lo, cur.max_joint_spd);
            RCLCPP_INFO(logger(), "Joint %zu: firmware limit set to %s %.1f deg to reach the rest pose", j + 1,
                        below ? "min" : "max", (below ? lo : hi) / 10.0);
        }
    }

    // Drives left energised by an earlier session keep heating: release them if the arm is at rest.
    if (release_at_rest_)
    {
        using namespace std::chrono_literals;
        auto js = piper_->getArmJointStates();
        for (int i = 0; i < 100 && !js.is_healthy; ++i)
        {
            std::this_thread::sleep_for(20ms);
            js = piper_->getArmJointStates();
        }
        std::this_thread::sleep_for(300ms); // low-speed status (enable bits) is slower than joints
        if (js.is_healthy && piper_->isEnabled())
        {
            const auto& v = js.value;
            state_pos_ = {mdToRad(v.joint_1), mdToRad(v.joint_2), mdToRad(v.joint_3),
                          mdToRad(v.joint_4), mdToRad(v.joint_5), mdToRad(v.joint_6)};
            releaseIfAtRest("Configured with the drives energised");
        }
    }
    RCLCPP_INFO(
        logger(), "Connected: firmware %s, profile %s, protocol V%d", firmware_.toString().c_str(),
        piper_cpp::toString(profile_.firmware).c_str(), profile_.protocolVersion()
    );

    return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn PiperHardware::on_activate(const rclcpp_lifecycle::State&)
{
    using namespace std::chrono_literals;
    using clock = std::chrono::steady_clock;
    if (!piper_)
    {
        RCLCPP_ERROR(logger(), "on_activate() before on_configure()");
        return hardware_interface::CallbackReturn::ERROR;
    }

    const auto status = piper_->getArmStatus();
    if (status.is_valid)
    {
        if (const char* fault = armStatusFault(status.value))
        {
            RCLCPP_ERROR(logger(), "Refusing to activate: %s. Clear it on the arm first.", fault);
            return hardware_interface::CallbackReturn::ERROR;
        }
    }

    // Fresh feedback first: commands are seeded from it.
    auto deadline = clock::now() + 2s;
    auto js = piper_->getArmJointStates();
    while (!js.is_healthy)
    {
        if (clock::now() > deadline)
        {
            RCLCPP_ERROR(logger(), "No joint feedback within 2 s");
            return hardware_interface::CallbackReturn::ERROR;
        }
        std::this_thread::sleep_for(10ms);
        js = piper_->getArmJointStates();
    }
    const auto& v = js.value;
    state_pos_ = {mdToRad(v.joint_1), mdToRad(v.joint_2), mdToRad(v.joint_3),
                  mdToRad(v.joint_4), mdToRad(v.joint_5), mdToRad(v.joint_6)};
    sent_pos_ = state_pos_;
    cmd_pos_ = state_pos_;
    cmd_vel_.fill(kNaN);
    cmd_eff_.fill(kNaN);
    cmd_kp_.fill(kNaN);
    cmd_kd_.fill(kNaN);

    // Stream the current pose in CPV before the drives are energised, so enabling cannot move
    // the arm towards a stale target. The claimed mode (if any) takes over on the first write.
    mode_ = DriveMode::Hold;
    if (!sendModeFrame())
    {
        RCLCPP_ERROR(logger(), "Failed to send the mode frame");
        return hardware_interface::CallbackReturn::ERROR;
    }
    for (size_t j = 0; j < kArmJoints; ++j)
        piper_->controlJointCpvPosition(static_cast<uint8_t>(j + 1), profile_.cpvPositionWire(j, sent_pos_[j]));

    // Enable the six joints one by one: the all-motors broadcast also enables the gripper,
    // which then jumps to its last target.
    for (uint8_t j = 1; j <= kArmJoints; ++j)
    {
        if (!piper_->enableMotor(static_cast<piper_cpp::MotorIndex>(j)))
        {
            RCLCPP_ERROR(logger(), "Failed to send enable for joint %u", j);
            return hardware_interface::CallbackReturn::ERROR;
        }
    }
    deadline = clock::now() + 5s;
    while (!piper_->isEnabled())
    {
        if (clock::now() > deadline)
        {
            RCLCPP_ERROR(logger(), "Joint drives did not report enabled within 5 s");
            return hardware_interface::CallbackReturn::ERROR;
        }
        std::this_thread::sleep_for(20ms);
    }

    // A CPV velocity budget of 0 makes a joint accept every target and never move. On S-V1.8-9
    // the drives only answer CPV parameter frames in CAN control with MOVE CPV selected, and a
    // written budget only sticks once the drive is enabled, so check it here, read back.
    const auto budget = static_cast<int32_t>(std::lround(cpv_contour_velocity_ * 1000.0));
    for (uint8_t j = 1; j <= kArmJoints; ++j)
    {
        auto vv = piper_->readCpvParam(j, piper_cpp::CpvParamType::ContourVelocity, 300ms);
        if (vv && *vv == 0)
        {
            piper_->writeCpvParam(j, piper_cpp::CpvParamType::ContourVelocity, budget, 300ms);
            vv = piper_->readCpvParam(j, piper_cpp::CpvParamType::ContourVelocity, 300ms);
        }
        if (!vv || *vv <= 0)
        {
            RCLCPP_ERROR(
                logger(), "Joint %u: CPV velocity budget is %s; CPV targets would be ignored", j,
                vv ? "0 and could not be set" : "unreadable"
            );
            return hardware_interface::CallbackReturn::ERROR;
        }
        RCLCPP_INFO(logger(), "Joint %u: CPV velocity budget %.3f rad/s", j, *vv / 1000.0);
    }

    if (with_gripper_)
    {
        auto gs = piper_->getGripperStates();
        deadline = clock::now() + 2s;
        while (!gs.is_healthy)
        {
            if (clock::now() > deadline)
            {
                RCLCPP_ERROR(logger(), "No gripper feedback within 2 s; set with_gripper:=false if none is fitted");
                return hardware_interface::CallbackReturn::ERROR;
            }
            std::this_thread::sleep_for(10ms);
            gs = piper_->getGripperStates();
        }
        if (gs.value.mode != piper_cpp::GripperMode::Width)
        {
            RCLCPP_ERROR(logger(), "Gripper is not in width mode; send it a width command first");
            return hardware_interface::CallbackReturn::ERROR;
        }
        gripper_state_pos_ = gs.value.grippers_angle * kUmToM;
        gripper_cmd_pos_ = gripper_state_pos_;
        gripper_sent_pos_ = -1.0; // force a send, which also enables the gripper at its current width
        if (!gs.value.foc_status.homing_status)
            RCLCPP_WARN(logger(), "Gripper not homed: the firmware ignores its targets until it is zeroed");
    }

    mode_ = driveModeFor(claims_).value_or(DriveMode::Hold);
    mode_dirty_ = true;
    first_cpv_frame_ = true;
    tx_failure_time_ = 0.0;
    cpv_since_send_.fill(1.0);
    disabled_since_.fill(0.0);
    active_.store(true, std::memory_order_release);
    RCLCPP_INFO(logger(), "Active, mode %s, holding the current pose", toString(mode_));
    return hardware_interface::CallbackReturn::SUCCESS;
}

bool PiperHardware::releaseIfAtRest(const char* when)
{
    // At the rest pose the arm sits on its mechanical stops: release the drives so they stop
    // heating (an energised idle arm runs hot). Anywhere else disabling would drop the arm, so the
    // drives keep holding.
    double worst = 0.0;
    for (std::size_t j = 0; j < kArmJoints; ++j)
        worst = std::max(worst, std::fabs(state_pos_[j] - rest_pose_[j]));
    if (worst > rest_tolerance_)
    {
        RCLCPP_WARN(logger(), "%s %.2f rad away from the rest pose: drives keep holding", when, worst);
        return false;
    }
    bool ok = piper_->disableRobot(); // joints 1-6 and the gripper
    for (int i = 0; ok && i < 50 && piper_->isEnabled(); ++i)
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    if (ok && !piper_->isEnabled())
    {
        RCLCPP_INFO(logger(), "%s at the rest pose: drives released (limp, not heating)", when);
        return true;
    }
    RCLCPP_WARN(logger(), "%s: could not confirm the drives released", when);
    return false;
}

hardware_interface::CallbackReturn PiperHardware::on_deactivate(const rclcpp_lifecycle::State&)
{
    active_.store(false, std::memory_order_release);
    if (release_at_rest_ && piper_)
    {
        releaseIfAtRest("Inactive");
        return hardware_interface::CallbackReturn::SUCCESS;
    }
    RCLCPP_INFO(logger(), "Inactive: no more commands, drives left enabled on their last target");
    return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn PiperHardware::on_error(const rclcpp_lifecycle::State&)
{
    active_.store(false, std::memory_order_release);
    if (piper_)
    {
        piper_->disconnectPort(std::chrono::milliseconds{200});
        piper_.reset();
    }
    RCLCPP_ERROR(logger(), "Error: commanding stopped and CAN port closed; drives left on their last target");
    return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn PiperHardware::on_cleanup(const rclcpp_lifecycle::State&)
{
    if (piper_)
    {
        piper_->disconnectPort(std::chrono::milliseconds{200});
        piper_.reset();
    }
    return hardware_interface::CallbackReturn::SUCCESS;
}

// ---------------------------------------------------------------------------------------------
// interfaces
// ---------------------------------------------------------------------------------------------

std::vector<hardware_interface::StateInterface> PiperHardware::export_state_interfaces()
{
    std::vector<hardware_interface::StateInterface> out;
    for (std::size_t i = 0; i < kArmJoints; ++i)
    {
        for (const auto& s : info_.joints[i].state_interfaces)
        {
            double* p = s.name == hardware_interface::HW_IF_POSITION   ? &state_pos_[i]
                        : s.name == hardware_interface::HW_IF_VELOCITY ? &state_vel_[i]
                        : s.name == hardware_interface::HW_IF_EFFORT   ? &state_eff_[i]
                                                                       : &gravity_[i];
            out.emplace_back(info_.joints[i].name, s.name, p);
        }
    }
    if (with_gripper_)
    {
        const auto& gj = info_.joints[kArmJoints];
        for (const auto& s : gj.state_interfaces)
        {
            if (s.name == hardware_interface::HW_IF_POSITION)
                out.emplace_back(gj.name, s.name, &gripper_state_pos_);
            else if (s.name == hardware_interface::HW_IF_EFFORT)
                out.emplace_back(gj.name, s.name, &gripper_state_eff_);
        }
    }
    for (const auto& gpio : info_.gpios)
    {
        for (const auto& s : gpio.state_interfaces)
        {
            double* p = s.name == "arm_status"   ? &gpio_arm_status_
                        : s.name == "ctrl_mode"  ? &gpio_ctrl_mode_
                        : s.name == "mode_feed"  ? &gpio_mode_feed_
                        : s.name == "err_code"   ? &gpio_err_code_
                        : s.name == "fault"      ? &gpio_fault_
                        : s.name == "drive_mode" ? &gpio_drive_mode_
                        : s.name == "tx_dropped" ? &gpio_tx_dropped_
                                                 : nullptr;
            if (p)
                out.emplace_back(gpio.name, s.name, p);
            else
                RCLCPP_WARN(logger(), "Ignoring unknown gpio state interface %s/%s", gpio.name.c_str(), s.name.c_str());
        }
    }
    return out;
}

std::vector<hardware_interface::CommandInterface> PiperHardware::export_command_interfaces()
{
    std::vector<hardware_interface::CommandInterface> out;
    for (std::size_t i = 0; i < kArmJoints; ++i)
    {
        for (const auto& c : info_.joints[i].command_interfaces)
        {
            double* p = c.name == hardware_interface::HW_IF_POSITION   ? &cmd_pos_[i]
                        : c.name == hardware_interface::HW_IF_VELOCITY ? &cmd_vel_[i]
                        : c.name == hardware_interface::HW_IF_EFFORT   ? &cmd_eff_[i]
                        : c.name == kKp                                ? &cmd_kp_[i]
                                                                       : &cmd_kd_[i];
            out.emplace_back(info_.joints[i].name, c.name, p);
        }
    }
    if (with_gripper_)
        out.emplace_back(info_.joints[kArmJoints].name, hardware_interface::HW_IF_POSITION, &gripper_cmd_pos_);
    return out;
}

int PiperHardware::jointIndex(const std::string& full_name, std::string& iface) const
{
    const auto slash = full_name.rfind('/');
    if (slash == std::string::npos)
        return -1;
    const std::string joint = full_name.substr(0, slash);
    for (std::size_t i = 0; i < kArmJoints; ++i)
    {
        if (info_.joints[i].name == joint)
        {
            iface = full_name.substr(slash + 1);
            return static_cast<int>(i);
        }
    }
    return -1;
}

// ---------------------------------------------------------------------------------------------
// mode switching
// ---------------------------------------------------------------------------------------------

hardware_interface::return_type PiperHardware::prepare_command_mode_switch(
    const std::vector<std::string>& start_interfaces, const std::vector<std::string>& stop_interfaces
)
{
    auto claims = claims_;
    const auto apply = [&](const std::vector<std::string>& names, bool on)
    {
        for (const auto& name : names)
        {
            std::string iface;
            const int j = jointIndex(name, iface);
            if (j < 0)
                continue; // the gripper or another component
            auto& c = claims[static_cast<size_t>(j)];
            if (iface == hardware_interface::HW_IF_POSITION)
                c.position = on;
            else if (iface == hardware_interface::HW_IF_VELOCITY)
                c.velocity = on;
            else if (iface == hardware_interface::HW_IF_EFFORT)
                c.effort = on;
            else if (iface == kKp)
                c.kp = on;
            else if (iface == kKd)
                c.kd = on;
        }
    };
    apply(stop_interfaces, false);
    apply(start_interfaces, true);
    const auto mode = driveModeFor(claims);
    if (!mode)
    {
        RCLCPP_ERROR(
            logger(),
            "Unsupported command interface combination: claim the same interfaces on all six joints, as "
            "position, position+velocity/effort(/kp/kd), or effort"
        );
        return hardware_interface::return_type::ERROR;
    }
    pending_claims_ = claims;
    pending_mode_ = *mode;
    return hardware_interface::return_type::OK;
}

hardware_interface::return_type
    PiperHardware::perform_command_mode_switch(const std::vector<std::string>&, const std::vector<std::string>&)
{
    claims_ = pending_claims_;
    // Seed every command from the measured pose so the new controller starts from where the arm
    // is; NaN means "not commanded" for the rest.
    cmd_pos_ = state_pos_;
    cmd_vel_.fill(kNaN);
    cmd_eff_.fill(kNaN);
    cmd_kp_.fill(kNaN);
    cmd_kd_.fill(kNaN);
    sent_pos_ = state_pos_;
    if (pending_mode_ != mode_)
    {
        mode_ = pending_mode_;
        mode_dirty_ = true;
        first_cpv_frame_ = true;
        cpv_since_send_.fill(1.0);
    }
    return hardware_interface::return_type::OK;
}

bool PiperHardware::sendModeFrame()
{
    since_mode_frame_ = 0.0;
    mode_dirty_ = false;
    if (mode_ == DriveMode::Mit)
        return piper_->sendMotionCtrl2(
            piper_cpp::CtrlMode::CanCmd, piper_cpp::MoveMode::MoveM, 0, piper_cpp::MitMode::MIT
        );
    return piper_->sendMotionCtrl2(
        piper_cpp::CtrlMode::CanCmd, piper_cpp::MoveMode::MoveCPV, 0, piper_cpp::MitMode::PositionVelocity
    );
}

// ---------------------------------------------------------------------------------------------
// read / write
// ---------------------------------------------------------------------------------------------

hardware_interface::return_type PiperHardware::read(const rclcpp::Time&, const rclcpp::Duration&)
{
    if (!piper_)
        return hardware_interface::return_type::ERROR;
    const bool active = active_.load(std::memory_order_acquire);

    const auto js = piper_->getArmJointStates();
    if (active && (!js.is_healthy || wallNow() - js.timestamp > feedback_timeout_))
    {
        RCLCPP_ERROR(logger(), "Joint feedback is stale (older than %.3f s)", feedback_timeout_);
        return hardware_interface::return_type::ERROR;
    }
    if (js.is_valid)
    {
        const auto& v = js.value;
        state_pos_ = {mdToRad(v.joint_1), mdToRad(v.joint_2), mdToRad(v.joint_3),
                      mdToRad(v.joint_4), mdToRad(v.joint_5), mdToRad(v.joint_6)};
    }
    if (gravity_model_)
        gravity_ = gravity_model_->compute(state_pos_);

    const auto hs = piper_->getArmHighSpeedFeedbacks();
    if (hs.is_valid)
    {
        for (std::size_t j = 0; j < kArmJoints; ++j)
        {
            const auto& fb = hs.value.high_spd_feedbacks[j];
            state_vel_[j] = fb.motor_speed * kMilliToUnit;
            state_eff_[j] = profile_.effortFromCurrentMilliamp(j, fb.current);
        }
    }

    const char* fault = nullptr;
    const auto status = piper_->getArmStatus();
    if (status.is_valid)
    {
        gpio_arm_status_ = static_cast<double>(status.value.arm_status);
        gpio_ctrl_mode_ = static_cast<double>(status.value.ctrl_mode);
        gpio_mode_feed_ = static_cast<double>(status.value.mode_feed);
        gpio_err_code_ = status.value.err_code;
        fault = armStatusFault(status.value);
    }
    const auto low = piper_->getArmLowSpeedFeedbacks();
    int fault_joint = -1;
    unsigned fault_code = 0;
    if (low.is_valid && !fault)
    {
        const double now = wallNow();
        for (std::size_t j = 0; j < kArmJoints; ++j)
        {
            const auto& drive = low.value.low_spd_feedbacks[j];
            // A drive fault only counts once it persists for a few status frames. Seen on
            // S-V1.8-9: single frames with the enable bit clear, and one with nearly every fault
            // bit set (0xFB) during a supply dip under load, each followed by healthy frames.
            const char* f = driveFault(drive, active);
            if (f)
            {
                const double debounce =
                    driveFault(drive, false) ? kFaultDebounce : kDisabledDebounce; // hard fault or de-energised
                if (disabled_since_[j] == 0.0)
                    disabled_since_[j] = now;
                if (now - disabled_since_[j] < debounce)
                    f = nullptr;
                else
                    RCLCPP_ERROR(
                        logger(), "Joint %zu drive status 0x%02X for %.0f ms, bus %.1f V", j + 1,
                        drive.foc_status_code, (now - disabled_since_[j]) * 1e3, drive.vol / 10.0
                    );
            }
            else
                disabled_since_[j] = 0.0;
            if (f)
            {
                fault = f;
                fault_joint = static_cast<int>(j) + 1;
                fault_code = drive.foc_status_code;
                break;
            }
        }
    }
    gpio_fault_ = fault ? 1.0 : 0.0;
    gpio_drive_mode_ = static_cast<double>(mode_);
    gpio_tx_dropped_ = static_cast<double>(piper_->txDropped());
    if (active && fault)
    {
        if (fault_joint > 0)
            RCLCPP_ERROR(logger(), "Stopping: joint %d %s (drive status 0x%02X)", fault_joint, fault, fault_code);
        else
            RCLCPP_ERROR(logger(), "Stopping: %s", fault);
        return hardware_interface::return_type::ERROR;
    }

    if (with_gripper_)
    {
        const auto gs = piper_->getGripperStates();
        if (active && !gs.is_healthy)
        {
            RCLCPP_ERROR(logger(), "Gripper feedback is stale");
            return hardware_interface::return_type::ERROR;
        }
        if (gs.is_valid && gs.value.mode == piper_cpp::GripperMode::Width)
        {
            gripper_state_pos_ = gs.value.grippers_angle * kUmToM;
            gripper_state_eff_ = gs.value.grippers_effort * kMilliToUnit;
        }
    }
    return hardware_interface::return_type::OK;
}

hardware_interface::return_type PiperHardware::failWrite(const char* what, double dt)
{
    tx_failure_time_ += dt;
    if (tx_failure_time_ < kMaxTxFailureTime)
        return hardware_interface::return_type::OK; // ride out short congestion: frames are re-sent
    const int err = piper_ ? piper_->lastSendErrno() : 0;
    RCLCPP_ERROR(
        logger(), "send failures for %.0f ms (%s): %s, %llu frames dropped in total", tx_failure_time_ * 1e3, what,
        err ? std::strerror(err) : "frame refused by the encoder",
        static_cast<unsigned long long>(piper_ ? piper_->txDropped() : 0)
    );
    return hardware_interface::return_type::ERROR;
}

hardware_interface::return_type PiperHardware::write(const rclcpp::Time&, const rclcpp::Duration& period)
{
    if (!piper_)
        return hardware_interface::return_type::ERROR;
    if (!active_.load(std::memory_order_acquire))
        return hardware_interface::return_type::OK;

    const double dt = std::clamp(period.seconds(), 1e-4, 0.1);
    since_mode_frame_ += dt;
    if ((mode_dirty_ || since_mode_frame_ >= mode_refresh_period_) && !sendModeFrame())
        return failWrite("mode frame", dt);

    bool ok = true;
    if (mode_ == DriveMode::Mit)
    {
        const auto& c = claims_[0];
        for (std::size_t j = 0; j < kArmJoints; ++j)
        {
            const double q = state_pos_[j];
            const double kp_default = c.position ? default_kp_[j] : 0.0;
            const double kd_default = c.position ? default_kd_[j] : 0.0;
            const double kp = c.kp ? std::clamp(orFallback(cmd_kp_[j], kp_default), 0.0, max_kp_) : kp_default;
            const double kd = c.kd ? std::clamp(orFallback(cmd_kd_[j], kd_default), 0.0, max_kd_) : kd_default;
            const double p = c.position ? clampAround(profile_.clampPosition(j, orFallback(cmd_pos_[j], q)), q,
                                                      max_position_error_)
                                        : q;
            const double vel = c.velocity ? orFallback(cmd_vel_[j], 0.0) : 0.0;
            const double tau = (c.effort ? orFallback(cmd_eff_[j], 0.0) : 0.0) + gravity_[j];
            const auto w = profile_.mitWire(j, p, vel, kp, kd, tau);
            ok &= piper_->controlJointMit(static_cast<uint8_t>(j + 1), w.pos_rad, w.vel, w.kp, w.kd, w.torque);
        }
    }
    else
    {
        const double max_step = max_cpv_velocity_ * dt;
        const int repeats = first_cpv_frame_ ? 2 : 1; // the firmware drops the first target after a mode change
        first_cpv_frame_ = false;
        for (std::size_t j = 0; j < kArmJoints; ++j)
        {
            const double desired = mode_ == DriveMode::Cpv ? orFallback(cmd_pos_[j], sent_pos_[j]) : sent_pos_[j];
            sent_pos_[j] = stepTowards(sent_pos_[j], profile_.clampPosition(j, desired), max_step);
            const double wire = profile_.cpvPositionWire(j, sent_pos_[j]);
            // Only changed targets go out every cycle; an unchanged one is refreshed at 10 Hz. The
            // USB-CAN adapter cannot carry six frames every 5 ms next to the arm's own feedback
            // (EAGAIN seen on a bench arm), and a held target needs no stream.
            cpv_since_send_[j] += dt;
            if (repeats == 1 && std::fabs(wire - cpv_last_wire_[j]) < 1e-6 && cpv_since_send_[j] < kCpvKeepAlive)
                continue;
            for (int r = 0; r < repeats; ++r)
                ok &= piper_->controlJointCpvPosition(static_cast<uint8_t>(j + 1), wire);
            cpv_last_wire_[j] = wire;
            cpv_since_send_[j] = 0.0;
        }
    }

    if (with_gripper_ && gripper_cmd_pos_ == gripper_cmd_pos_) // NaN: nobody commands the gripper
    {
        gripper_since_send_ += dt;
        const auto& range = profile_.gripper_range_m;
        const double g = std::clamp(gripper_cmd_pos_, range[0], range[1]);
        // Only on a real change, at most 20 Hz, plus a 2 Hz keep-alive: feedback noise must not
        // turn into a gripper frame every cycle.
        const bool changed = std::fabs(g - gripper_sent_pos_) > 5e-4;
        if ((changed && gripper_since_send_ >= 0.05) || gripper_since_send_ > 0.5)
        {
            const auto effort = static_cast<uint16_t>(std::lround(gripper_max_effort_nm_ * 1000.0));
            ok &= piper_->controlGripper(
                static_cast<int32_t>(std::lround(g * kMToUm)), effort, piper_cpp::GripperStatusCode::Enable
            );
            gripper_sent_pos_ = g;
            gripper_since_send_ = 0.0;
        }
    }

    if (!ok)
        return failWrite("command frames", dt);
    tx_failure_time_ = 0.0;
    return hardware_interface::return_type::OK;
}

} // namespace piper_cpp_ros

PLUGINLIB_EXPORT_CLASS(piper_cpp_ros::PiperHardware, hardware_interface::SystemInterface)
