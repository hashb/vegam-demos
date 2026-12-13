// Milling with a diagonal joint stiffness and force opposing the feed.
// C = J K^-1 J^T describes translation at the cutter contact point. The
// cutting force is -k_c J qd, so the deflection norm is linear in path speed.
#ifndef VEGAM_DEMOS_EXT_TOOL_DEFLECTION_HPP
#define VEGAM_DEMOS_EXT_TOOL_DEFLECTION_HPP

#include <cmath>
#include <limits>
#include <memory>
#include <stdexcept>
#include <utility>
#include <vegam/constraint.hpp>
#include <vegam/constraint/joint_torque.hpp>
#include <vegam/constraint/limit_functions.hpp>
#include <vegam/geometric_path.hpp>

#include "robot_model.hpp"

namespace vegam_ext {

class CutterCompliance {
 public:
  using Ptr = std::shared_ptr<const CutterCompliance>;

  CutterCompliance(const RobotModel& model, const VectorX& stiffness, double cuttingCoefficient)
      : m_model(model), m_cuttingCoefficient(cuttingCoefficient) {
    if (stiffness.size() != model.dof() || !stiffness.allFinite() || (stiffness.array() <= 0).any())
      throw std::invalid_argument("CutterCompliance: expected one finite positive stiffness per joint");
    if (!std::isfinite(cuttingCoefficient) || cuttingCoefficient < 0)
      throw std::invalid_argument("CutterCompliance: cutting coefficient must be finite and non-negative");
    m_inverseStiffness = stiffness.cwiseInverse();
  }

  const RobotModel& model() const { return m_model; }

  Mat3 compliance(const MatrixX& J) const {
    return J * m_inverseStiffness.asDiagonal() * J.transpose();
  }

  Vec3 resistingForce(const Vec3& velocity, double engagement) const {
    if (!(engagement >= 0 && engagement <= 1))
      throw std::invalid_argument("CutterCompliance: engagement must be between zero and one");
    return -m_cuttingCoefficient * engagement * velocity;
  }

  Vec3 displacement(const VectorX& q, const VectorX& qd, double engagement) const {
    const MatrixX J = m_model.toolJacobian(q);
    return compliance(J) * resistingForce(J * qd, engagement);
  }

  VectorX processTorque(const VectorX& q, const VectorX& qd, double engagement) const {
    const MatrixX J = m_model.toolJacobian(q);
    return -J.transpose() * resistingForce(J * qd, engagement);
  }

 private:
  RobotModel m_model;
  VectorX m_inverseStiffness;
  double m_cuttingCoefficient;
};

class ToolDeflection : public vegam::LinearConstraint {
 public:
  ToolDeflection(CutterCompliance::Ptr cutter, double tolerance,
                 vegam::constraint::ScalarLimitFn engagement = nullptr)
      : LinearConstraint(0, 0, true, false, true), m_cutter(std::move(cutter)),
        m_tolerance(tolerance), m_engagement(std::move(engagement)) {
    if (!m_cutter || !std::isfinite(tolerance) || tolerance <= 0)
      throw std::invalid_argument("ToolDeflection: a cutter and a finite positive tolerance are required");
  }

  bool isPositionDependent() const override { return static_cast<bool>(m_engagement); }

  void limitRatios(vegam::value_type s, const vegam::Vector& q, const vegam::Vector& qd,
                   const vegam::Vector&, const vegam::Vector&, vegam::Vector& ratios) const override {
    normRatio(deflection(s, q, qd), m_tolerance, ratios);
  }

  std::ostream& print(std::ostream& os) const override {
    return LinearConstraint::print(os << "ToolDeflection\n");
  }

 protected:
  void computeParamsImpl(const vegam::GeometricPath& path, const vegam::Vector& gridpoints,
                         vegam::Vectors&, vegam::Vectors&, vegam::Vectors&, vegam::Matrices&,
                         vegam::Vectors&, vegam::Bounds&, vegam::Bounds& xbound) const override {
    const auto q = path.eval(gridpoints, 0), qs = path.eval(gridpoints, 1);
    for (Eigen::Index i = 0; i < gridpoints.size(); ++i) {
      const double coefficient = deflection(gridpoints[i], q[i], qs[i]);
      const double maxSpeed = coefficient > 0 ? m_tolerance / coefficient : std::numeric_limits<double>::infinity();
      xbound[i] << 0, maxSpeed * maxSpeed;
    }
  }

 private:
  double deflection(double s, const vegam::Vector& q, const vegam::Vector& qd) const {
    return m_cutter->displacement(q, qd, m_engagement ? m_engagement(s) : 1).norm();
  }

  CutterCompliance::Ptr m_cutter;
  double m_tolerance;
  vegam::constraint::ScalarLimitFn m_engagement;
};

// Preserve the quadratic velocity terms in JointTorque. The motor torque
// needed to oppose the cutting force is proportional to sqrt(x), so it is
// supplied through the solver's separate linear-velocity term.
class CuttingTorque : public vegam::constraint::JointTorque {
 public:
  CuttingTorque(CutterCompliance::Ptr cutter, const VectorX& lower, const VectorX& upper,
                vegam::constraint::ScalarLimitFn engagement = nullptr)
      : JointTorque(lower, upper), m_cutter(std::move(cutter)), m_engagement(std::move(engagement)) {
    if (!m_cutter || m_cutter->model().dof() != dof())
      throw std::invalid_argument("CuttingTorque: expected one torque limit per cutter joint");
  }

  bool isPositionDependent() const override { return static_cast<bool>(m_engagement); }
  bool hasStaticPart() const override { return true; }

  void computeInverseDynamics(const VectorX& q, const VectorX& qd, const VectorX& qdd,
                              VectorX& tau) const override {
    m_cutter->model().inverseDynamics(q, qd, qdd, tau);
  }

  bool computeLinearVelocityTerm(const vegam::GeometricPath& path, const VectorX& gridpoints,
                                 vegam::Vectors& Fv) const override {
    const auto q = path.eval(gridpoints, 0), qs = path.eval(gridpoints, 1);
    Fv.resize(q.size());
    for (Eigen::Index i = 0; i < gridpoints.size(); ++i) {
      const auto tau = m_cutter->processTorque(q[i], qs[i], engagementAt(gridpoints[i]));
      Fv[i].resize(2 * dof());
      Fv[i] << tau, -tau;
    }
    return true;
  }

  void limitRatios(vegam::value_type s, const VectorX& q, const VectorX& qd, const VectorX& qdd,
                   const VectorX&, VectorX& ratios) const override {
    VectorX tau;
    computeInverseDynamics(q, qd, qdd, tau);
    tau += m_cutter->processTorque(q, qd, engagementAt(s));
    checkTorques(tau);
    boxRatios(tau, m_lower, m_upper, m_excludeZero, ratios);
  }

 private:
  double engagementAt(double s) const { return m_engagement ? m_engagement(s) : 1; }
  CutterCompliance::Ptr m_cutter;
  vegam::constraint::ScalarLimitFn m_engagement;
};

}  // namespace vegam_ext

#endif
