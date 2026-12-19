// Friction between an object and a tray. The tray's local +Z is the upward
// normal. The contact force per unit mass is R(q)^T (a_world - g_world).
// Ported from examples/mujoco_ur5e/stack.py with a moving tray frame.
#ifndef VEGAM_DEMOS_EXT_TRAY_FRICTION_HPP
#define VEGAM_DEMOS_EXT_TRAY_FRICTION_HPP

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>
#include <vegam/constraint.hpp>
#include <vegam/constraint/limit_functions.hpp>
#include <vegam/geometric_path.hpp>

#include "robot_model.hpp"

namespace vegam_ext {

class TrayFriction : public vegam::LinearConstraint {
 public:
  // A scale of one enforces the cone. Larger values add an allowance in
  // units of the level tray's static friction so an empty tray can move freely.
  TrayFriction(const RobotModel& model, double mu, vegam::constraint::ScalarLimitFn scale = nullptr)
      : LinearConstraint(kSides, 3, !scale, false, false),
        m_model(model), m_scale(std::move(scale)) {
    if (!std::isfinite(mu) || mu <= 0)
      throw std::invalid_argument("TrayFriction: friction coefficient must be finite and positive");
    const double pi = std::acos(-1.0);
    const double innerMu = mu * std::cos(pi / kSides);
    m_reference = innerMu * m_model.gravity().norm();
    // The polygon is inscribed in the circular cone so all feasible forces
    // satisfy |f_xy| <= mu f_z. Opposing rows also enforce f_z >= 0 at scale 1.
    for (int i = 0; i < kSides; ++i) {
      const double angle = i * 2 * pi / kSides;
      m_rows.row(i) << std::cos(angle), std::sin(angle), -innerMu;
    }
  }

  bool isPositionDependent() const override { return static_cast<bool>(m_scale); }
  bool hasStaticPart(const vegam::GeometricPath&, const vegam::Vector&) const override {
    return true;
  }

  void limitRatios(const Eigen::Ref<const vegam::Vector>& s, const Eigen::Ref<const vegam::Matrix>& q,
                   const Eigen::Ref<const vegam::Matrix>& qd, const Eigen::Ref<const vegam::Matrix>& qdd,
                   const Eigen::Ref<const vegam::Matrix>&, vegam::Matrix& ratios) const override {
    ratios.resize(kSides, s.size());
    for (Eigen::Index i = 0; i < s.size(); ++i) {
      const double slack = allowance(s[i]);
      const auto force = m_model.toolMotion(q.col(i), qd.col(i), qdd.col(i)).a;
      // Normalize the signed distance from each linear bound. This also detects
      // lift-off and works when a tilted tray cannot support a stationary object.
      const double normalizer = std::max(m_reference + slack, 1e-9);
      ratios.col(i) = (1 + ((m_rows * force).array() - slack) / normalizer).max(0.0).matrix();
    }
  }

  std::ostream& print(std::ostream& os) const override {
    return LinearConstraint::print(os << "TrayFriction (tool frame)\n");
  }

 protected:
  void computeParamsImpl(const vegam::GeometricPath& path, const vegam::Vector& gridpoints,
                         vegam::Vectors& a, vegam::Vectors& b, vegam::Vectors& c,
                         vegam::Matrices& F, vegam::Vectors& g, vegam::Bounds&,
                         vegam::Bounds&) const override {
    if (path.dof() != m_model.dof())
      throw std::invalid_argument("TrayFriction: the path and tray model have different dof");
    const auto q = path.eval(gridpoints, 0), qs = path.eval(gridpoints, 1), qss = path.eval(gridpoints, 2);
    const vegam::Vector zero = vegam::Vector::Zero(path.dof());
    for (std::size_t i = 0; i < q.size(); ++i) {
      // a(q, qd, qdd) is affine in qdd and quadratic in qd. Subtract the
      // gravity term from the two dynamic evaluations to isolate their coefficients.
      c[i] = m_model.toolMotion(q[i], zero, zero).a;
      a[i] = m_model.toolMotion(q[i], zero, qs[i]).a - c[i];
      b[i] = m_model.toolMotion(q[i], qs[i], qss[i]).a - c[i];
    }
    for (std::size_t i = 0; i < F.size(); ++i) {
      F[i] = m_rows;
      g[i] = vegam::Vector::Constant(kSides, allowance(gridpoints[static_cast<Eigen::Index>(i)]));
    }
  }

 private:
  double allowance(double s) const {
    const double factor = m_scale ? m_scale(s) : 1.0;
    if (!std::isfinite(factor) || factor < 1)
      throw std::invalid_argument("TrayFriction: scale must be finite and at least one");
    return m_reference * (factor - 1);
  }

  static constexpr int kSides = 8;
  RobotModel m_model;
  vegam::constraint::ScalarLimitFn m_scale;
  Eigen::Matrix<double, kSides, 3> m_rows;
  double m_reference;
};

}  // namespace vegam_ext

#endif
