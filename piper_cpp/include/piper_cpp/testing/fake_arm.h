#pragma once

// A protocol-level stand-in for a PiPER / PiPER-X arm, for tests and offline development. It
// answers on any socket that carries one `can_frame` per datagram (a socketpair end or a raw CAN
// socket bound to vcan), streams feedback like the real controller, and moves its joints towards
// whatever target the host commands. It applies the firmware's sign conventions in reverse, so a
// host that forgets a sign flip drives the fake the wrong way, exactly as it would the real arm.
//
// It is a protocol fake, not a dynamics model: joints move at a fixed speed towards the target.

#include "piper_cpp/arm_profile.h"

#include <linux/can.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <map>
#include <mutex>
#include <string>
#include <thread>

namespace piper_cpp::testing
{

class FakeArm
{
public:
    struct Options
    {
        ArmModel model = ArmModel::PiperX;
        std::string firmware = "S-V1.8-9";
        double feedback_hz = 200.0;
        double joint_speed = 2.0; ///< rad/s towards the target
        std::array<double, 6> initial_position{0.0, 0.5, -0.5, 0.0, 0.0, 0.0};
    };

    /// Serve `fd` (not owned) until destruction.
    FakeArm(int fd, Options options)
        : fd_(fd), opt_(options),
          profile_(ArmProfile::make(options.model, firmwareProfileFor(*FirmwareVersion::parse(options.firmware))))
    {
        position_ = opt_.initial_position;
        target_ = position_;
        thread_ = std::thread([this] { run(); });
    }
    explicit FakeArm(int fd) : FakeArm(fd, Options{}) {}

    ~FakeArm()
    {
        stop_ = true;
        thread_.join();
    }

    FakeArm(const FakeArm &) = delete;
    FakeArm &operator=(const FakeArm &) = delete;

    // ---- Inspection ----
    std::array<double, 6> position() const
    {
        std::lock_guard<std::mutex> l(m_);
        return position_;
    }
    std::array<double, 6> target() const
    {
        std::lock_guard<std::mutex> l(m_);
        return target_;
    }
    bool enabled(size_t joint) const
    {
        std::lock_guard<std::mutex> l(m_);
        return enabled_.at(joint);
    }
    uint8_t moveMode() const { return move_mode_.load(); }
    uint8_t mitModeByte() const { return mit_mode_.load(); }
    double gripperWidth() const
    {
        std::lock_guard<std::mutex> l(m_);
        return gripper_width_;
    }
    /// Frames received per CAN ID.
    size_t received(uint32_t id) const
    {
        std::lock_guard<std::mutex> l(m_);
        auto it = rx_count_.find(id);
        return it == rx_count_.end() ? 0 : it->second;
    }
    /// Last MIT gains and wire torque per joint, decoded (kp, kd, torque in wire N*m).
    std::array<double, 3> lastMit(size_t joint) const
    {
        std::lock_guard<std::mutex> l(m_);
        return last_mit_.at(joint);
    }
    int32_t contourVelocity(size_t joint) const
    {
        std::lock_guard<std::mutex> l(m_);
        return vv_.at(joint);
    }

    // ---- Fault injection ----
    void setArmStatus(uint8_t status) { arm_status_ = status; }
    void setFeedbackEnabled(bool on) { feedback_on_ = on; }
    void setDriveFaultBits(size_t joint, uint8_t bits)
    {
        std::lock_guard<std::mutex> l(m_);
        fault_bits_.at(joint) = bits;
    }
    void setContourVelocity(size_t joint, int32_t vv)
    {
        std::lock_guard<std::mutex> l(m_);
        vv_.at(joint) = vv;
    }

private:
    using clock = std::chrono::steady_clock;
    static constexpr double kPi = 3.14159265358979323846;

    static int32_t be32(const uint8_t *d)
    {
        return static_cast<int32_t>(
            (uint32_t(d[0]) << 24) | (uint32_t(d[1]) << 16) | (uint32_t(d[2]) << 8) | uint32_t(d[3])
        );
    }
    static void putBe32(uint8_t *d, int32_t v)
    {
        const auto u = static_cast<uint32_t>(v);
        d[0] = u >> 24;
        d[1] = u >> 16;
        d[2] = u >> 8;
        d[3] = u;
    }
    static void putBe16(uint8_t *d, int16_t v)
    {
        const auto u = static_cast<uint16_t>(v);
        d[0] = u >> 8;
        d[1] = u;
    }
    static double uintToFloat(uint32_t x, double lo, double hi, int bits)
    {
        return x * (hi - lo) / double((1u << bits) - 1) + lo;
    }

    void send(uint32_t id, std::initializer_list<uint8_t> bytes)
    {
        can_frame f{};
        f.can_id = id;
        f.can_dlc = static_cast<uint8_t>(bytes.size());
        std::copy(bytes.begin(), bytes.end(), f.data);
        sendFrame(f);
    }
    void sendFrame(const can_frame &f) { (void)::send(fd_, &f, sizeof(f), MSG_DONTWAIT | MSG_NOSIGNAL); }

    void run()
    {
        const auto period = std::chrono::duration<double>(1.0 / opt_.feedback_hz);
        auto next = clock::now();
        while (!stop_)
        {
            pollfd pfd{fd_, POLLIN, 0};
            const auto wait_ms = std::max<long>(
                0, std::chrono::duration_cast<std::chrono::milliseconds>(next - clock::now()).count()
            );
            if (::poll(&pfd, 1, static_cast<int>(wait_ms)) > 0 && (pfd.revents & POLLIN))
            {
                can_frame f{};
                if (::recv(fd_, &f, sizeof(f), 0) == static_cast<ssize_t>(sizeof(f)))
                    handle(f);
                continue;
            }
            if (clock::now() >= next)
            {
                step(period.count());
                if (feedback_on_)
                    publish();
                next += std::chrono::duration_cast<clock::duration>(period);
            }
        }
    }

    void handle(const can_frame &f)
    {
        std::lock_guard<std::mutex> l(m_);
        ++rx_count_[f.can_id];
        const uint8_t *d = f.data;
        switch (f.can_id)
        {
        case 0x4AF:
            sendFirmware();
            break;
        case 0x471: // enable / disable: [motor 1-6 or 7=all, 0x02 enable / 0x01 disable]
        {
            const bool on = d[1] == 0x02;
            if (d[0] == 7 || d[0] == 0xFF)
                enabled_.fill(on);
            else if (d[0] >= 1 && d[0] <= 6)
                enabled_[d[0] - 1] = on;
            break;
        }
        case 0x150: // e-stop / resume
            if (d[0] == 0x01)
                target_ = position_;
            break;
        case 0x151:
        {
            ctrl_mode_ = d[0];
            uint8_t mm = d[1];
            if (profile_.protocolVersion() >= 3 && mm == 0x06)
                mm = 0x04; // report MOVE M as the semantic value
            move_mode_ = mm;
            mit_mode_ = d[3];
            break;
        }
        case 0x155:
        case 0x156:
        case 0x157:
        {
            const size_t j = (f.can_id - 0x155) * 2;
            target_[j] = be32(d) * 1e-3 * kPi / 180.0;
            target_[j + 1] = be32(d + 4) * 1e-3 * kPi / 180.0;
            break;
        }
        case 0x159:
            gripper_width_ = be32(d) * 1e-6;
            break;
        case 0x181:
        case 0x182:
        case 0x183:
        case 0x184:
        case 0x185:
        case 0x186:
            handleCpv(f.can_id - 0x181, f);
            break;
        case 0x15A:
        case 0x15B:
        case 0x15C:
        case 0x15D:
        case 0x15E:
        case 0x15F:
            handleMit(f.can_id - 0x15A, d);
            break;
        default:
            break;
        }
    }

    void handleCpv(size_t j, const can_frame &f)
    {
        // The real arm (S-V1.8-9) ignores CPV frames unless in CAN control with MOVE CPV.
        if (ctrl_mode_ != 0x01 || move_mode_ != 0x05)
            return;
        const uint8_t *d = f.data;
        const char mode = static_cast<char>(d[0]);
        const char a = static_cast<char>(d[1]), b = static_cast<char>(d[2]);
        const int32_t value = be32(d + 3);
        if (mode == 'w')
        {
            if (a == 'p' && b == 'o')
                target_[j] = value * 1e-3 * kPi / 180.0 * profile_.cpv_position_sign[j];
            else if (a == 'v' && b == 'v' && enabled_[j])
                vv_[j] = value; // the real drive only keeps a budget written while enabled
            send(f.can_id, {0xAC});
        }
        else if (mode == 'r')
        {
            const int32_t answer = (a == 'v' && b == 'v') ? vv_[j]
                                   : (a == 'p' && b == 'o')
                                       ? static_cast<int32_t>(std::lround(position_[j] * 180000.0 / kPi))
                                       : 0;
            can_frame r{};
            r.can_id = f.can_id;
            r.can_dlc = 7;
            r.data[0] = 'a';
            r.data[1] = d[1];
            r.data[2] = d[2];
            putBe32(r.data + 3, answer);
            sendFrame(r);
        }
    }

    void handleMit(size_t j, const uint8_t *d)
    {
        const uint32_t p = (uint32_t(d[0]) << 8) | d[1];
        const uint32_t kp = ((uint32_t(d[3]) & 0x0F) << 8) | d[4];
        const uint32_t kd = (uint32_t(d[5]) << 4) | (d[6] >> 4);
        double torque;
        if (profile_.protocolVersion() >= 3)
            torque = uintToFloat(((uint32_t(d[6]) & 0x0F) << 8) | d[7], -16.0, 16.0, 12);
        else
            torque = uintToFloat(((uint32_t(d[6]) & 0x0F) << 4) | (d[7] >> 4), -8.0, 8.0, 8);
        const double s = profile_.mit_sign[j];
        target_[j] = s * uintToFloat(p, -12.5, 12.5, 16);
        last_mit_[j] = {uintToFloat(kp, 0.0, 500.0, 12), uintToFloat(kd, -5.0, 5.0, 12), s * torque};
    }

    void step(double dt)
    {
        std::lock_guard<std::mutex> l(m_);
        for (size_t j = 0; j < 6; ++j)
        {
            if (!enabled_[j])
                continue;
            const double err = target_[j] - position_[j];
            const double max = opt_.joint_speed * dt;
            const double move = std::clamp(err, -max, max);
            position_[j] += move;
            velocity_[j] = move / dt;
        }
    }

    void publish()
    {
        std::array<double, 6> pos, vel;
        std::array<bool, 6> en;
        std::array<uint8_t, 6> faults;
        double gw;
        {
            std::lock_guard<std::mutex> l(m_);
            pos = position_;
            vel = velocity_;
            en = enabled_;
            faults = fault_bits_;
            gw = gripper_width_;
        }
        const auto mdeg = [](double rad) { return static_cast<int32_t>(std::lround(rad * 180000.0 / kPi)); };
        send(0x2A1, {ctrl_mode_.load(), arm_status_.load(), move_mode_.load(), 0, 0, 0, 0, 0});
        for (size_t k = 0; k < 3; ++k)
        {
            can_frame f{};
            f.can_id = 0x2A5 + k;
            f.can_dlc = 8;
            putBe32(f.data, mdeg(pos[2 * k]));
            putBe32(f.data + 4, mdeg(pos[2 * k + 1]));
            sendFrame(f);
        }
        for (size_t j = 0; j < 6; ++j)
        {
            can_frame hs{};
            hs.can_id = 0x251 + j;
            hs.can_dlc = 8;
            putBe16(hs.data, static_cast<int16_t>(std::lround(vel[j] * 1000.0)));
            putBe16(hs.data + 2, 100); // 0.1 A
            putBe32(hs.data + 4, mdeg(pos[j]));
            sendFrame(hs);
        }
        if (++tick_ % 10 == 0)
        {
            for (size_t j = 0; j < 6; ++j)
            {
                const uint8_t foc = static_cast<uint8_t>((en[j] ? 0x40 : 0x00) | faults[j]);
                send(0x261 + j, {0x01, 0xF4, 0x00, 0x1E, 30, foc, 0x00, 0x64});
            }
        }
        can_frame g{};
        g.can_id = 0x2A8;
        g.can_dlc = 8;
        putBe32(g.data, static_cast<int32_t>(std::lround(gw * 1e6)));
        putBe16(g.data + 4, 0);
        g.data[6] = 0xC0; // enabled + homed
        g.data[7] = 0x00; // width mode
        sendFrame(g);
    }

    void sendFirmware()
    {
        std::string block(88, '\0');
        block.replace(0, 8, "H-V1.2-1");
        block.replace(60, opt_.firmware.size(), opt_.firmware);
        for (size_t i = 0; i < block.size(); i += 8)
        {
            can_frame f{};
            f.can_id = 0x4AF;
            f.can_dlc = 8;
            std::memcpy(f.data, block.data() + i, 8);
            sendFrame(f);
        }
    }

    int fd_;
    Options opt_;
    ArmProfile profile_;
    mutable std::mutex m_;
    std::array<double, 6> position_{}, target_{}, velocity_{};
    std::array<bool, 6> enabled_{};
    std::array<uint8_t, 6> fault_bits_{};
    std::array<int32_t, 6> vv_{};
    std::array<std::array<double, 3>, 6> last_mit_{};
    double gripper_width_ = 0.05;
    std::map<uint32_t, size_t> rx_count_;
    std::atomic<uint8_t> ctrl_mode_{0}, move_mode_{0}, mit_mode_{0}, arm_status_{0};
    std::atomic<bool> feedback_on_{true}, stop_{false};
    uint64_t tick_ = 0;
    std::thread thread_;
};

} // namespace piper_cpp::testing
