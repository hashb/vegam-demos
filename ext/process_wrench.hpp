// Joint torque limits with an external tool-frame process wrench applied along
// the path: tau = ID(q, qd, qdd) + scale(s) * J(q)^T * R(q) * [f_tool; m_tool].
// Because the external wrench depends on q(s) and s (not qd or qdd), it adds
// directly to the static torque term c(s) of vegam's JointTorque constraint.
#ifndef VEGAM_DEMOS_EXT_PROCESS_WRENCH_HPP
#define VEGAM_DEMOS_EXT_PROCESS_WRENCH_HPP

#include <stdexcept>
#include <utility>
#include <vegam/constraint/joint_torque.hpp>
#include <vegam/constraint/limit_functions.hpp>
#include <vegam/geometric_path.hpp>

#include "robot_model.hpp"

namespace vegam_ext {

class ProcessTorque : public vegam::constraint::JointTorque {
 public:
  ProcessTorque(const RobotModel& model, const Vec3& forceTool, const Vec3& momentTool,
                const VectorX& lower, const VectorX& upper,
                vegam::constraint::ScalarLimitFn scale = nullptr)
      : JointTorque(vegam::constraint::Limits(lower, upper)),
        m_model(model),
        m_force(forceTool),
        m_moment(momentTool),
        m_scale(std::move(scale)) {
    if (m_model.dof() != dof())
      throw std::invalid_argument("ProcessTorque: expected one torque limit per model joint");
    if (!m_force.allFinite() || !m_moment.allFinite())
      throw std::invalid_argument("ProcessTorque: wrench components must be finite");
  }

  bool isPositionDependent() const override { return static_cast<bool>(m_scale); }
  bool hasStaticPart(const vegam::GeometricPath&, const vegam::Vector&) const override {
    return true;
  }

  void computeInverseDynamics(const VectorX& q, const VectorX& qd, const VectorX& qdd,
                              VectorX& tau) const override {
    m_model.inverseDynamics(q, qd, qdd, tau);
  }

  void limitRatios(const Eigen::Ref<const vegam::Vector>& s, const Eigen::Ref<const vegam::Matrix>& q,
                   const Eigen::Ref<const vegam::Matrix>& qd, const Eigen::Ref<const vegam::Matrix>& qdd,
                   const Eigen::Ref<const vegam::Matrix>&, vegam::Matrix& ratios) const override {
    ratios.resize(dof(), s.size());
    VectorX tau;
    for (Eigen::Index i = 0; i < s.size(); ++i) {
      const VectorX qi = q.col(i);
      computeInverseDynamics(qi, qd.col(i), qdd.col(i), tau);
      const double w = scaleAt(s[i]);
      if (w != 0) tau += w * m_model.wrenchTorque(qi, m_force, m_moment);
      checkTorques(tau);
      boxRatios(tau, m_lower, m_upper, m_excludeZero, ratios.col(i));
    }
  }

 protected:
  void computeParamsImpl(const vegam::GeometricPath& path, const vegam::Vector& gridpoints,
                         vegam::Vectors& a, vegam::Vectors& b, vegam::Vectors& c,
                         vegam::Matrices& F, vegam::Vectors& g, vegam::Bounds& ubound,
                         vegam::Bounds& xbound) const override {
    JointTorque::computeParamsImpl(path, gridpoints, a, b, c, F, g, ubound, xbound);
    const auto qs = path.eval(gridpoints, 0);
    for (Eigen::Index i = 0; i < gridpoints.size(); ++i) {
      const double w = scaleAt(gridpoints[i]);
      if (w != 0) c[i] += w * m_model.wrenchTorque(qs[i], m_force, m_moment);
    }
  }

 private:
  double scaleAt(double s) const { return m_scale ? m_scale(s) : 1.0; }

  RobotModel m_model;
  Vec3 m_force;
  Vec3 m_moment;
  vegam::constraint::ScalarLimitFn m_scale;
};

}  // namespace vegam_ext

#endif
