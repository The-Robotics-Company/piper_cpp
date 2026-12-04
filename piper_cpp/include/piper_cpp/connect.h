#pragma once

#include "piper_cpp/arm_profile.h"
#include "piper_cpp/interface/piper_interface_v2.h"

#include <chrono>
#include <functional>
#include <memory>
#include <optional>
#include <string>

namespace piper_cpp
{

/// Ask the arm for its firmware tag and wait for it. Works with either protocol class: the
/// firmware query and reply are the same in V2 and V3. The port must be connected.
std::optional<FirmwareVersion> readFirmwareVersion(
    PiperInterfaceV2 &arm, std::chrono::milliseconds timeout = std::chrono::milliseconds(2000)
);

/// An arm interface of the protocol its firmware speaks, with the matching profile.
struct PiperConnection
{
    std::unique_ptr<PiperInterfaceV2> arm; ///< A PiperInterfaceV3 when the firmware needs it.
    FirmwareVersion firmware;
    ArmProfile profile;
};

/// Builds a fresh, unconnected transport. Called once to probe the firmware and once more to
/// open the arm with the right protocol class.
using TransportFactory = std::function<std::unique_ptr<StdCanInterface>()>;

/// Probe the firmware over a V2 interface, then open the arm with the protocol class and
/// profile that firmware needs. Blocking (up to `timeout` for the probe).
///
/// @throws std::runtime_error if the firmware cannot be read.
PiperConnection connectPiper(
    const TransportFactory &make_transport, ArmModel model,
    std::chrono::milliseconds timeout = std::chrono::milliseconds(2000)
);

/// As above on a SocketCAN interface by name (e.g. "can0"). The interface must be up at 1 Mbit/s.
PiperConnection connectPiper(
    const std::string &can_name, ArmModel model, std::chrono::milliseconds timeout = std::chrono::milliseconds(2000)
);

} // namespace piper_cpp
