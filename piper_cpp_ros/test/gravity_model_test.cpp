// Gravity model on the real PiPER-X description (expanded from piper_x_description at test time).
#include "piper_cpp_ros/gravity_model.hpp"

#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <cstdio>
#include <memory>
#include <string>

#include "ament_index_cpp/get_package_share_directory.hpp"

using piper_cpp_ros::GravityModel;

namespace
{

std::string expandXacro(const std::string& args = "")
{
    const auto share = ament_index_cpp::get_package_share_directory("piper_x_description");
    const std::string cmd = "xacro " + share + "/urdf/piper_x.urdf.xacro use_mock_hardware:=true " + args;
    std::unique_ptr<FILE, int (*)(FILE*)> pipe(popen(cmd.c_str(), "r"), pclose);
    if (!pipe)
        throw std::runtime_error("cannot run xacro");
    std::string out;
    char buf[4096];
    while (size_t n = fread(buf, 1, sizeof(buf), pipe.get()))
        out.append(buf, n);
    return out;
}

const std::array<std::string, 6> kJoints{"joint1", "joint2", "joint3", "joint4", "joint5", "joint6"};

} // namespace

TEST(GravityModel, MatchesTheGradientOfPotentialEnergy)
{
    GravityModel model(expandXacro(), kJoints);
    // A few poses across the workspace, inside the PiPER-X limits.
    const std::array<std::array<double, 6>, 4> poses{{
        {0.0, 0.5, -0.5, 0.0, 0.0, 0.0},
        {0.7, 1.2, -1.0, 0.4, -0.6, 1.0},
        {-1.2, 2.0, -2.0, -1.0, 1.0, -2.0},
        {0.3, 0.1, -0.1, 0.2, 0.3, 0.0},
    }};
    for (const auto& q : poses)
    {
        const auto tau = model.compute(q);
        for (size_t j = 0; j < 6; ++j)
        {
            const double h = 1e-6;
            auto qp = q, qm = q;
            qp[j] += h;
            qm[j] -= h;
            const double dU = (model.potentialEnergy(qp) - model.potentialEnergy(qm)) / (2 * h);
            EXPECT_NEAR(tau[j], dU, 1e-5) << "joint " << j + 1;
        }
    }
}

TEST(GravityModel, ShoulderCarriesTheLoad)
{
    GravityModel model(expandXacro(), kJoints);
    const auto tau = model.compute({0.0, 1.0, -0.8, 0.0, 0.0, 0.0});
    EXPECT_NEAR(tau[0], 0.0, 1e-6) << "the base joint's axis is vertical";
    EXPECT_GT(std::fabs(tau[1]), 1.0) << "the shoulder holds the arm";
    EXPECT_GT(std::fabs(tau[1]), std::fabs(tau[4]));
}

TEST(GravityModel, PayloadAddsTorque)
{
    const auto urdf = expandXacro();
    GravityModel bare(urdf, kJoints);
    GravityModel loaded(urdf, kJoints, GravityModel::Payload{0.5, {0.0, 0.0, 0.1}});
    const std::array<double, 6> q{0.0, 1.0, -0.8, 0.0, 0.0, 0.0};
    EXPECT_GT(std::fabs(loaded.compute(q)[1]), std::fabs(bare.compute(q)[1]) + 0.5);
}

TEST(GravityModel, PrefixedJointsAndMissingJoints)
{
    const auto urdf = expandXacro("prefix:=left_");
    EXPECT_NO_THROW(GravityModel(
        urdf, {"left_joint1", "left_joint2", "left_joint3", "left_joint4", "left_joint5", "left_joint6"}
    ));
    EXPECT_THROW(GravityModel(urdf, kJoints), std::runtime_error);
    EXPECT_THROW(GravityModel("<robot/>", kJoints), std::runtime_error);
}
