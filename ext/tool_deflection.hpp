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

  void limitRatios(const Eigen::Ref<const vegam::Vector>& s, const Eigen::Ref<const vegam::Matrix>& q,
                   const Eigen::Ref<const vegam::Matrix>& qd, const Eigen::Ref<const vegam::Matrix>&,
                   const Eigen::Ref<const vegam::Matrix>&, vegam::Matrix& ratios) const override {
    ratios.resize(1, s.size());
    for (Eigen::Index i = 0; i < s.size(); ++i)
      ratios(0, i) = normRatio(deflection(s[i], q.col(i), qd.col(i)), m_tolerance);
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

// Joint torque limits with the reaction to the cutting force on top of the
// rigid-body inverse dynamics. The cutting torque is P(s) * sd, linear in the
// path speed sd = sqrt(x), which the canonical form a u + b x + c cannot hold.
// Each row replaces sd by its tangent at the speed w where the row binds at
// zero path acceleration, sd <= x / (2 w) + w / 2. The bound is exact at w
// and conservative at every other speed, so a cruise limited by the cutting
// torque keeps its exact speed; only accelerating through that limit costs a
// little time. Rows on which the cutting torque helps drop it (also conservative).
class CuttingTorque : public vegam::LinearConstraint {
 public:
  CuttingTorque(CutterCompliance::Ptr cutter, const VectorX& lower, const VectorX& upper,
                vegam::constraint::ScalarLimitFn engagement = nullptr)
      : LinearConstraint(2 * lower.size(), 2 * lower.size(), true, false, false),
        m_cutter(std::move(cutter)), m_lower(lower), m_upper(upper), m_engagement(std::move(engagement)) {
    if (!m_cutter || m_cutter->model().dof() != lower.size() || upper.size() != lower.size())
      throw std::invalid_argument("CuttingTorque: expected one torque limit per cutter joint");
    if (!(m_lower.array() <= 0).all() || !(m_upper.array() >= 0).all())
      throw std::invalid_argument("CuttingTorque: torque limits must contain zero");
  }

  bool isPositionDependent() const override { return static_cast<bool>(m_engagement); }
  bool hasStaticPart(const vegam::GeometricPath&, const vegam::Vector&) const override {
    return true;
  }

  void limitRatios(const Eigen::Ref<const vegam::Vector>& s, const Eigen::Ref<const vegam::Matrix>& q,
                   const Eigen::Ref<const vegam::Matrix>& qd, const Eigen::Ref<const vegam::Matrix>& qdd,
                   const Eigen::Ref<const vegam::Matrix>&, vegam::Matrix& ratios) const override {
    ratios.resize(m_lower.size(), s.size());
    VectorX tau;
    for (Eigen::Index i = 0; i < s.size(); ++i) {
      const VectorX qi = q.col(i), qdi = qd.col(i);
      m_cutter->model().inverseDynamics(qi, qdi, qdd.col(i), tau);
      tau += m_cutter->processTorque(qi, qdi, engagementAt(s[i]));
      boxRatios(tau, m_lower, m_upper, false, ratios.col(i));
    }
  }

  std::ostream& print(std::ostream& os) const override {
    return LinearConstraint::print(os << "CuttingTorque\n");
  }

 protected:
  void computeParamsImpl(const vegam::GeometricPath& path, const VectorX& gridpoints,
                         vegam::Vectors& a, vegam::Vectors& b, vegam::Vectors& c,
                         vegam::Matrices& F, vegam::Vectors& g, vegam::Bounds&,
                         vegam::Bounds&) const override {
    const Eigen::Index n = m_lower.size();
    if (path.dof() != n) throw std::invalid_argument("CuttingTorque: the path and cutter have different dof");
    // Rows 0..n-1 bound +tau <= upper and rows n..2n-1 bound -tau <= -lower,
    // each on its own copy of the torque, so that each gets its own tangent.
    F[0].setZero();
    F[0].topLeftCorner(n, n).setIdentity();
    F[0].bottomRightCorner(n, n) = -MatrixX::Identity(n, n);
    g[0] << m_upper, -m_lower;
    const auto q = path.eval(gridpoints, 0), qs = path.eval(gridpoints, 1), qss = path.eval(gridpoints, 2);
    const VectorX zero = VectorX::Zero(n);
    VectorX c0, a0, b0;
    for (std::size_t i = 0; i < q.size(); ++i) {
      const RobotModel& model = m_cutter->model();
      model.inverseDynamics(q[i], zero, zero, c0);
      model.inverseDynamics(q[i], zero, qs[i], a0);
      model.inverseDynamics(q[i], qs[i], qss[i], b0);
      a0 -= c0;
      b0 -= c0;
      const VectorX p = m_cutter->processTorque(q[i], qs[i], engagementAt(gridpoints[static_cast<Eigen::Index>(i)]));
      a[i] << a0, a0;
      b[i] << b0, b0;
      c[i] << c0, c0;
      for (Eigen::Index j = 0; j < n; ++j) {
        // Row "sign * tau_j <= limit": B x + P sd + C <= G at u = 0.
        for (int side = 0; side < 2; ++side) {
          const double sign = side == 0 ? 1 : -1, P = sign * p[j];
          if (!(P > 0)) continue;
          const double w = bindingSpeed(sign * b0[j], P, sign * c0[j], side == 0 ? m_upper[j] : -m_lower[j]);
          const Eigen::Index r = j + side * n;
          b[i][r] += sign * P / (2 * w);
          c[i][r] += sign * P * w / 2;
        }
      }
    }
  }

 private:
  // The speed w > 0 at which B w^2 + P w + C = G (P > 0), the tangent point
  // of the row. Without such a speed the row never binds at zero path
  // acceleration and any tangent point is valid: take the vertex, or a unit speed.
  static double bindingSpeed(double B, double P, double C, double G) {
    constexpr double kMin = 1e-6;
    const double D = C - G;
    if (B == 0) return D < 0 ? std::max(-D / P, kMin) : kMin;
    const double disc = P * P - 4 * B * D;
    if (disc < 0) return B < 0 ? std::max(-P / (2 * B), kMin) : kMin;
    // Positive root, written to avoid cancellation.
    const double root = 2 * -D / (P + std::sqrt(disc));
    if (root > 0) return std::max(root, kMin);
    return B < 0 ? std::max(-P / (2 * B), kMin) : kMin;
  }

  double engagementAt(double s) const { return m_engagement ? m_engagement(s) : 1; }
  CutterCompliance::Ptr m_cutter;
  VectorX m_lower, m_upper;
  vegam::constraint::ScalarLimitFn m_engagement;
};

}  // namespace vegam_ext

#endif
