// CPV parameter frames (0x181-0x186) and firmware-based protocol selection.
#include "piper_cpp/connect.h"
#include "piper_cpp/interface/piper_interface_v3.h"
#include "test_support.h"

#include <gtest/gtest.h>

#include <atomic>
#include <cstring>
#include <thread>

using namespace piper_cpp;
using namespace test_support;

namespace
{

can_frame cpvAnswer(uint32_t id, char a, char b, int32_t value)
{
    const auto u = static_cast<uint32_t>(value);
    return frame(id, {'a', static_cast<uint8_t>(a), static_cast<uint8_t>(b), static_cast<uint8_t>(u >> 24),
                      static_cast<uint8_t>(u >> 16), static_cast<uint8_t>(u >> 8), static_cast<uint8_t>(u)});
}

/// Answers the interface's frames on `peer` like an arm would, until stopped.
class FakeArm
{
public:
    FakeArm(int peer, std::string firmware_tag) : peer_(peer), tag_(std::move(firmware_tag))
    {
        thread_ = std::thread([this] { run(); });
    }
    ~FakeArm()
    {
        stop_ = true;
        thread_.join();
    }
    std::atomic<int32_t> vv{0}; ///< contour velocity the fake drives report

private:
    void run()
    {
        while (!stop_)
        {
            const auto f = receiveFrame(peer_, 20ms);
            if (!f)
                continue;
            const auto deadline = steady_clock::now() + 1s;
            if (f->can_id == 0x4AF)
                replyFirmware(deadline);
            else if (f->can_id >= 0x181 && f->can_id <= 0x186 && f->data[0] == 'r')
                sendFrame(peer_, cpvAnswer(f->can_id, f->data[1], f->data[2], vv.load()), deadline);
            else if (f->can_id >= 0x181 && f->can_id <= 0x186 && f->data[0] == 'w')
            {
                if (f->data[1] == 'v' && f->data[2] == 'v')
                    vv = static_cast<int32_t>(
                        (uint32_t(f->data[3]) << 24) | (uint32_t(f->data[4]) << 16) | (uint32_t(f->data[5]) << 8) |
                        f->data[6]
                    );
                sendFrame(peer_, frame(f->can_id, {0xAC}), deadline);
            }
        }
    }
    void replyFirmware(steady_clock::time_point deadline)
    {
        // 88-byte info block streamed as 8-byte frames; software version at offset 60.
        std::string block(88, '\0');
        block.replace(0, 8, "H-V1.2-1");
        block.replace(60, tag_.size(), tag_);
        for (size_t i = 0; i < block.size(); i += 8)
        {
            can_frame f{};
            f.can_id = 0x4AF;
            f.can_dlc = 8;
            std::memcpy(f.data, block.data() + i, 8);
            sendFrame(peer_, f, deadline);
        }
    }

    int peer_;
    std::string tag_;
    std::atomic<bool> stop_{false};
    std::thread thread_;
};

/// A transport factory over fresh socketpairs, each served by its own FakeArm.
struct FakeArmFactory
{
    std::string tag;
    std::vector<std::unique_ptr<FakeArm>> arms;
    std::vector<int> peers;
    ~FakeArmFactory()
    {
        arms.clear();
        for (int fd : peers)
            ::close(fd);
    }
    std::unique_ptr<StdCanInterface> make()
    {
        int sv[2];
        if (socketpair(AF_UNIX, SOCK_SEQPACKET, 0, sv) != 0)
            throw std::runtime_error("socketpair");
        peers.push_back(sv[1]);
        if (!tag.empty())
            arms.push_back(std::make_unique<FakeArm>(sv[1], tag));
        return std::make_unique<StdCanInterface>(sv[0]);
    }
};

} // namespace

TEST(Cpv, PositionFrameIsWritePoInMilliDegrees)
{
    auto bus = makeBus<PiperInterfaceV3>();
    ASSERT_TRUE(bus.piper->connectPort(false, false, false));
    ASSERT_TRUE(bus.piper->controlJointCpvPosition(4, -0.5));
    const auto f = receiveFrame(bus.peer);
    ASSERT_TRUE(f);
    EXPECT_EQ(f->can_id, 0x184u);
    EXPECT_EQ(f->can_dlc, 7);
    EXPECT_EQ(f->data[0], 'w');
    EXPECT_EQ(f->data[1], 'p');
    EXPECT_EQ(f->data[2], 'o');
    const int32_t v = static_cast<int32_t>(
        (uint32_t(f->data[3]) << 24) | (uint32_t(f->data[4]) << 16) | (uint32_t(f->data[5]) << 8) | f->data[6]
    );
    EXPECT_EQ(v, -28648); // -0.5 rad = -28.6479 deg
}

TEST(Cpv, RejectsBadInput)
{
    auto bus = makeBus<PiperInterfaceV2>();
    ASSERT_TRUE(bus.piper->connectPort(false, false, false));
    EXPECT_FALSE(bus.piper->controlJointCpvPosition(0, 0.0));
    EXPECT_FALSE(bus.piper->controlJointCpvPosition(7, 0.0));
    EXPECT_FALSE(bus.piper->controlJointCpvPosition(1, std::nan("")));
    EXPECT_FALSE(bus.piper->sendCpvParam(1, 'x', CpvParamType::Position, 0));
    EXPECT_FALSE(receiveFrame(bus.peer, 50ms));
}

TEST(Cpv, ReadAndWriteWaitForTheArm)
{
    FakeArmFactory factory{"S-V1.8-9"};
    PiperInterfaceV3 arm(factory.make());
    ASSERT_TRUE(arm.connectPort(false, false, true));
    factory.arms.back()->vv = 0;

    const auto vv = arm.readCpvParam(2, CpvParamType::ContourVelocity, 500ms);
    ASSERT_TRUE(vv);
    EXPECT_EQ(*vv, 0);
    ASSERT_TRUE(arm.writeCpvParam(2, CpvParamType::ContourVelocity, 3000, 500ms));
    EXPECT_EQ(arm.readCpvParam(2, CpvParamType::ContourVelocity, 500ms), 3000);
    EXPECT_TRUE(arm.getCpvReply(2).seq >= 3);
    arm.disconnectPort();
}

TEST(Cpv, ReadTimesOutWithoutAnArm)
{
    auto bus = makeBus<PiperInterfaceV2>();
    ASSERT_TRUE(bus.piper->connectPort(false, false, true));
    EXPECT_FALSE(bus.piper->readCpvParam(1, CpvParamType::Position, 50ms));
    EXPECT_FALSE(bus.piper->writeCpvParam(1, CpvParamType::Position, 1, 50ms));
}

TEST(Connect, SelectsProtocolV3ForNewFirmware)
{
    FakeArmFactory factory{"S-V1.8-9"};
    auto conn = connectPiper([&] { return factory.make(); }, ArmModel::PiperX, 1000ms);
    EXPECT_EQ(conn.firmware, (FirmwareVersion{1, 8, 9}));
    EXPECT_EQ(conn.profile.firmware, FirmwareProfile::V189);
    EXPECT_EQ(conn.arm->getProtocolVersion(), 3);
    EXPECT_EQ(conn.profile.model, ArmModel::PiperX);
}

TEST(Connect, SelectsProtocolV2ForOldFirmware)
{
    FakeArmFactory factory{"S-V1.8-7"};
    auto conn = connectPiper([&] { return factory.make(); }, ArmModel::PiperX, 1000ms);
    EXPECT_EQ(conn.profile.firmware, FirmwareProfile::V183);
    EXPECT_EQ(conn.arm->getProtocolVersion(), 2);
}

TEST(Connect, ThrowsWhenTheArmIsSilent)
{
    FakeArmFactory factory{""};
    EXPECT_THROW(connectPiper([&] { return factory.make(); }, ArmModel::PiperX, 200ms), std::runtime_error);
}
