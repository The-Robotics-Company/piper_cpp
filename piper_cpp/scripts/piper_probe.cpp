// Read-only health check of an arm: firmware, detected profile, feedback rates, joint angles,
// drive status and CPV velocity budgets. Sends queries only: never enables, moves or changes
// a mode or parameter.
//
//   piper_probe [can0] [piper_x|piper]
#include "piper_cpp/connect.h"

#include <chrono>
#include <cstdio>
#include <thread>

using namespace piper_cpp;
using namespace std::chrono_literals;

int main(int argc, char **argv)
{
    const std::string can = argc > 1 ? argv[1] : "can0";
    const auto model = parseArmModel(argc > 2 ? argv[2] : "piper_x");
    if (!model)
    {
        std::fprintf(stderr, "unknown model\n");
        return 2;
    }
    try
    {
        auto conn = connectPiper(can, *model);
        auto &arm = *conn.arm;
        if (!arm.connectPort(false, true, true))
        {
            std::fprintf(stderr, "cannot open %s\n", can.c_str());
            return 1;
        }
        std::this_thread::sleep_for(1500ms);
        std::printf("firmware   %s -> profile %s, protocol V%d, model %s\n", conn.firmware.toString().c_str(),
                    toString(conn.profile.firmware).c_str(), conn.profile.protocolVersion(),
                    toString(conn.profile.model).c_str());

        const auto st = arm.getArmStatus();
        std::printf("status     valid=%d %.0f Hz ctrl_mode=0x%02X arm_status=0x%02X mode_feed=0x%02X err=0x%04X\n",
                    st.is_valid, st.hz, unsigned(st.value.ctrl_mode), unsigned(st.value.arm_status),
                    unsigned(st.value.mode_feed), st.value.err_code);
        const auto js = arm.getArmJointStates();
        const auto &j = js.value;
        std::printf("joints     %.0f Hz deg: %.2f %.2f %.2f %.2f %.2f %.2f\n", js.hz, j.joint_1 / 1e3,
                    j.joint_2 / 1e3, j.joint_3 / 1e3, j.joint_4 / 1e3, j.joint_5 / 1e3, j.joint_6 / 1e3);
        const auto hs = arm.getArmHighSpeedFeedbacks();
        std::printf("effort Nm ");
        for (size_t k = 0; k < 6; ++k)
            std::printf(" %.3f", conn.profile.effortFromCurrentMilliamp(k, hs.value.high_spd_feedbacks[k].current));
        std::printf("   (%.0f Hz)\n", hs.hz);
        const auto low = arm.getArmLowSpeedFeedbacks();
        for (size_t k = 0; k < 6; ++k)
        {
            const auto &d = low.value.low_spd_feedbacks[k];
            std::printf("drive J%zu   %.1f V  foc %d C  motor %d C  status 0x%02X (enabled=%d)\n", k + 1, d.vol / 10.0,
                        d.foc_temp, d.motor_temp, d.foc_status_code, d.foc_status.driver_enable_status);
        }
        const auto g = arm.getGripperStates();
        std::printf("gripper    valid=%d width %.4f m  effort %.3f  status 0x%02X homed=%d\n", g.is_valid,
                    g.value.grippers_angle * 1e-6, g.value.grippers_effort * 1e-3, g.value.status_code,
                    g.value.foc_status.homing_status);
        for (uint8_t k = 1; k <= 6; ++k)
        {
            const auto vv = arm.readCpvParam(k, CpvParamType::ContourVelocity, 300ms);
            std::printf("cpv J%u     velocity budget %s\n", k, vv ? std::to_string(*vv).c_str() : "(no answer)");
        }
        arm.disconnectPort();
    }
    catch (const std::exception &e)
    {
        std::fprintf(stderr, "error: %s\n", e.what());
        return 1;
    }
    return 0;
}
