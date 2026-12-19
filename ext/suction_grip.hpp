// Suction grip wrench constraint: a vacuum gripper with several cups holds a
// payload (a case, a sheet) on the tool frame; every cup has a limit on the
// force pulling it off (normal) and on the force sliding it (shear).
//
// The gripper has to apply the wrench that moves the payload against gravity,
// W = I (a - g) + velocity terms, at the tool frame: force and moment, from
// the linear and angular acceleration of the payload. The cups share it as a
// rigid plate on equally stiff cups (the least-squares split, by the
// pseudo-inverse of the cup layout): a moment about an in-plane axis loads
// the cups on one side more (peel), a moment about the tool axis adds shear.
// W is linear in the joint accelerations and quadratic in the velocities, so
// along a path it is a(s) s'' + b(s) s'^2 + c(s): a second-order
// vegam::LinearConstraint with 6 variables (the wrench).
//
// Ported from vegam's Python example examples/mujoco_ur5e/suction.py, which
// uses the linear acceleration only, adding the angular part: the moment of
// a large case or sheet turning about the cups.
//
// Tool frame: z out of the flange, into the payload. The cups touch the
// payload in the plane z = 0 at (x_i, y_i).
#ifndef VEGAM_DEMOS_EXT_SUCTION_GRIP_HPP
#define VEGAM_DEMOS_EXT_SUCTION_GRIP_HPP

#include <Eigen/Dense>

#include <algorithm>
#include <memory>
#include <stdexcept>
#include <utility>
#include <vector>
#include <vegam/constraint.hpp>
#include <vegam/constraint/limit_functions.hpp>
#include <vegam/geometric_path.hpp>

#include "robot_model.hpp"

namespace vegam_ext {

// The gripper and its payload: the robot model (whose payload is the held
// object), cup positions and per-cup limits.
class SuctionGripModel {
 public:
  // `cups`: (x, y) in the tool frame. `pull`: largest normal force per cup
  // pulling the payload off [N]. `shear`: largest in-plane force per cup [N],
  // applied to |fx| + |fy| (a diamond inside the friction circle).
  SuctionGripModel(const RobotModel& model, std::vector<Eigen::Vector2d> cups, double pull,
                   double shear)
      : m_model(model), m_cups(std::move(cups)), m_pull(pull), m_shear(shear) {
    const int n = static_cast<int>(m_cups.size());
    if (n < 3) throw std::invalid_argument("SuctionGrip: at least 3 cups");
    if (!(pull > 0) || !(shear > 0)) throw std::invalid_argument("SuctionGrip: limits must be positive");
    // Cup forces f (3 per cup, on the payload) to the wrench (force, moment about the origin).
    MatrixX A = MatrixX::Zero(6, 3 * n);
    for (int i = 0; i < n; ++i) {
      const Vec3 r(m_cups[i][0], m_cups[i][1], 0);
      A.block<3, 3>(0, 3 * i).setIdentity();
      Mat3 K;
      K << 0, -r[2], r[1], r[2], 0, -r[0], -r[1], r[0], 0;
      A.block<3, 3>(3, 3 * i) = K;
    }
    const Eigen::CompleteOrthogonalDecomposition<MatrixX> cod(A);
    if (cod.rank() < 6) throw std::invalid_argument("SuctionGrip: the cups must not be collinear");
    const MatrixX split = cod.pseudoInverse();  // 3n x 6
    // Rows: pull of each cup (the force toward the flange, -z), then the four
    // shear diamond sides +-fx +-fy of each cup.
    m_rows.resize(5 * n, 6);
    m_limits.resize(5 * n);
    for (int i = 0; i < n; ++i) {
      m_rows.row(i) = -split.row(3 * i + 2);
      m_limits[i] = pull;
      int k = n + 4 * i;
      for (double sx : {1.0, -1.0})
        for (double sy : {1.0, -1.0}) {
          m_rows.row(k) = sx * split.row(3 * i) + sy * split.row(3 * i + 1);
          m_limits[k++] = shear;
        }
    }
  }

  int cups() const { return static_cast<int>(m_cups.size()); }
  const RobotModel& model() const { return m_model; }
  const MatrixX& rows() const { return m_rows; }
  const VectorX& limits() const { return m_limits; }

  // Wrench of the gripper on the payload (force, moment about the tool frame
  // origin, tool frame).
  Eigen::Matrix<double, 6, 1> wrench(const VectorX& q, const VectorX& qd, const VectorX& qdd) const {
    const FrameMotion m = m_model.toolMotion(q, qd, qdd);
    Vec3 f, n;
    m_model.payload().wrench(m.w, m.wd, m.a, f, n);
    Eigen::Matrix<double, 6, 1> w;
    w << f, n;
    return w;
  }

  // Per cup: pull / pull limit, then (|fx| + |fy|) / shear limit (2 n values).
  VectorX ratios(const VectorX& q, const VectorX& qd, const VectorX& qdd) const {
    const VectorX v = m_rows * wrench(q, qd, qdd);
    const int n = cups();
    VectorX r(2 * n);
    for (int i = 0; i < n; ++i) {
      r[i] = std::max(0.0, v[i]) / m_pull;
      r[n + i] = v.segment(n + 4 * i, 4).maxCoeff() / m_shear;
    }
    return r;
  }

 private:
  RobotModel m_model;
  std::vector<Eigen::Vector2d> m_cups;
  double m_pull, m_shear;
  MatrixX m_rows;
  VectorX m_limits;
};

class SuctionGrip : public vegam::LinearConstraint {
 public:
  using Ptr = std::shared_ptr<const SuctionGripModel>;

  // `scale(s)` multiplies the cup limits along the path (null: constant).
  SuctionGrip(Ptr grip, vegam::constraint::ScalarLimitFn scale = nullptr)
      : LinearConstraint(grip->rows().rows(), 6, !scale, false, false),
        m_grip(std::move(grip)),
        m_scale(std::move(scale)) {}

  bool isPositionDependent() const override { return static_cast<bool>(m_scale); }
  // gravity
  bool hasStaticPart(const vegam::GeometricPath&, const vegam::Vector&) const override {
    return true;
  }

  void limitRatios(const Eigen::Ref<const vegam::Vector>& s, const Eigen::Ref<const vegam::Matrix>& q,
                   const Eigen::Ref<const vegam::Matrix>& qd, const Eigen::Ref<const vegam::Matrix>& qdd,
                   const Eigen::Ref<const vegam::Matrix>&, vegam::Matrix& ratios) const override {
    ratios.resize(2 * m_grip->cups(), s.size());
    for (Eigen::Index i = 0; i < s.size(); ++i) {
      const double k = m_scale ? m_scale(s[i]) : 1.0;
      ratios.col(i) = m_grip->ratios(q.col(i), qd.col(i), qdd.col(i)) / k;
    }
  }

  std::ostream& print(std::ostream& os) const override {
    os << "SuctionGrip (" << m_grip->cups() << " cups)\n";
    return LinearConstraint::print(os);
  }

 protected:
  void computeParamsImpl(const vegam::GeometricPath& path, const vegam::Vector& gridpoints,
                         vegam::Vectors& a, vegam::Vectors& b, vegam::Vectors& c,
                         vegam::Matrices& F, vegam::Vectors& g, vegam::Bounds&,
                         vegam::Bounds&) const override {
    if (path.dof() != m_grip->model().dof())
      throw std::invalid_argument("SuctionGrip: the path and the robot model have different dof");
    const vegam::Vectors qs = path.eval(gridpoints, 0), dqs = path.eval(gridpoints, 1),
                         ddqs = path.eval(gridpoints, 2);
    const VectorX zero = VectorX::Zero(path.dof());
    for (std::size_t i = 0; i < qs.size(); ++i) {
      c[i] = m_grip->wrench(qs[i], zero, zero);
      a[i] = m_grip->wrench(qs[i], zero, dqs[i]) - c[i];
      b[i] = m_grip->wrench(qs[i], dqs[i], ddqs[i]) - c[i];
    }
    if (!m_scale) {
      F[0] = m_grip->rows();
      g[0] = m_grip->limits();
      return;
    }
    for (Eigen::Index i = 0; i < gridpoints.size(); ++i) {
      F[i] = m_grip->rows();
      g[i] = m_grip->limits() * m_scale(gridpoints[i]);
    }
  }

 private:
  Ptr m_grip;
  vegam::constraint::ScalarLimitFn m_scale;
};

}  // namespace vegam_ext

#endif
