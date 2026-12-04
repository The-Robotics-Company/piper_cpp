#include "piper_cpp_ros/gravity_model.hpp"

#include <stdexcept>

#include <pinocchio/algorithm/energy.hpp>
#include <pinocchio/algorithm/joint-configuration.hpp>
#include <pinocchio/algorithm/rnea.hpp>
#include <pinocchio/multibody/data.hpp>
#include <pinocchio/multibody/model.hpp>
#include <pinocchio/parsers/urdf.hpp>

namespace piper_cpp_ros
{

struct GravityModel::Impl
{
    pinocchio::Model model;
    pinocchio::Data data;
    Eigen::VectorXd q;
    std::array<Eigen::Index, 6> idx_q{}; ///< index into q of each arm joint
    std::array<Eigen::Index, 6> idx_v{}; ///< index into the generalized force of each arm joint
};

GravityModel::GravityModel(
    const std::string& urdf, const std::array<std::string, 6>& arm_joints, const Payload& payload,
    const std::array<double, 3>& gravity
)
    : impl_(std::make_unique<Impl>())
{
    auto& m = impl_->model;
    try
    {
        pinocchio::urdf::buildModelFromXML(urdf, m);
    }
    catch (const std::exception& e)
    {
        throw std::runtime_error(std::string("cannot build a model from the URDF: ") + e.what());
    }
    m.gravity.linear(Eigen::Vector3d(gravity[0], gravity[1], gravity[2]));

    for (size_t i = 0; i < 6; ++i)
    {
        if (!m.existJointName(arm_joints[i]))
            throw std::runtime_error("joint '" + arm_joints[i] + "' is not in the URDF");
        const auto id = m.getJointId(arm_joints[i]);
        if (m.nqs[id] != 1 || m.nvs[id] != 1)
            throw std::runtime_error("joint '" + arm_joints[i] + "' is not a single-DOF joint");
        impl_->idx_q[i] = m.idx_qs[id];
        impl_->idx_v[i] = m.idx_vs[id];
    }

    if (payload.mass > 0.0)
    {
        const auto tip = m.getJointId(arm_joints[5]);
        const Eigen::Vector3d com(payload.com[0], payload.com[1], payload.com[2]);
        m.appendBodyToJoint(
            tip, pinocchio::Inertia(payload.mass, com, Eigen::Matrix3d::Zero()), pinocchio::SE3::Identity()
        );
    }

    impl_->data = pinocchio::Data(m);
    // Everything but the arm joints (gripper fingers) stays at the neutral configuration.
    impl_->q = pinocchio::neutral(m);
}

GravityModel::~GravityModel() = default;
GravityModel::GravityModel(GravityModel&&) noexcept = default;
GravityModel& GravityModel::operator=(GravityModel&&) noexcept = default;

std::array<double, 6> GravityModel::compute(const std::array<double, 6>& q)
{
    auto& d = *impl_;
    for (size_t i = 0; i < 6; ++i)
        d.q[d.idx_q[i]] = q[i];
    const auto& g = pinocchio::computeGeneralizedGravity(d.model, d.data, d.q);
    std::array<double, 6> tau{};
    for (size_t i = 0; i < 6; ++i)
        tau[i] = g[d.idx_v[i]];
    return tau;
}

double GravityModel::potentialEnergy(const std::array<double, 6>& q)
{
    auto& d = *impl_;
    for (size_t i = 0; i < 6; ++i)
        d.q[d.idx_q[i]] = q[i];
    return pinocchio::computePotentialEnergy(d.model, d.data, d.q);
}

} // namespace piper_cpp_ros
