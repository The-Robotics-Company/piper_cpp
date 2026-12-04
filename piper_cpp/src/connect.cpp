#include "piper_cpp/connect.h"

#include "piper_cpp/interface/piper_interface_v3.h"

#include <stdexcept>
#include <thread>

namespace piper_cpp
{

std::optional<FirmwareVersion> readFirmwareVersion(PiperInterfaceV2 &arm, std::chrono::milliseconds timeout)
{
    using clock = std::chrono::steady_clock;
    const auto deadline = clock::now() + timeout;
    // The reply is a handful of frames; re-ask a few times in case the first query was lost.
    const auto resend_every = std::max(timeout / 4, std::chrono::milliseconds(100));
    auto next_send = clock::now();
    while (clock::now() < deadline)
    {
        if (clock::now() >= next_send)
        {
            if (!arm.requestFirmwareVersion())
                return std::nullopt;
            next_send = clock::now() + resend_every;
        }
        if (const auto tag = arm.getFirmwareVersion())
        {
            if (auto version = FirmwareVersion::parse(*tag))
                return version;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    return std::nullopt;
}

PiperConnection connectPiper(const TransportFactory &make_transport, ArmModel model, std::chrono::milliseconds timeout)
{
    std::optional<FirmwareVersion> firmware;
    {
        PiperInterfaceV2 probe(make_transport());
        if (!probe.connectPort(/*can_init=*/false, /*piper_init=*/false, /*start_threads=*/true))
            throw std::runtime_error("connectPiper: cannot open the CAN transport");
        firmware = readFirmwareVersion(probe, timeout);
        probe.disconnectPort();
    }
    if (!firmware)
        throw std::runtime_error("connectPiper: no firmware version reply from the arm");

    PiperConnection conn;
    conn.firmware = *firmware;
    conn.profile = ArmProfile::make(model, firmwareProfileFor(*firmware));
    if (conn.profile.protocolVersion() >= 3)
        conn.arm = std::make_unique<PiperInterfaceV3>(make_transport());
    else
        conn.arm = std::make_unique<PiperInterfaceV2>(make_transport());
    return conn;
}

PiperConnection connectPiper(const std::string &can_name, ArmModel model, std::chrono::milliseconds timeout)
{
    return connectPiper(
        [&can_name] {
            return std::make_unique<StdCanInterface>(
                can_name, 1000000, /*judge_flag=*/true, /*auto_init=*/false
            );
        },
        model, timeout
    );
}

} // namespace piper_cpp
