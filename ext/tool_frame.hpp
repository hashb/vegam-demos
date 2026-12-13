// Tool motion in the tool frame: the velocity, acceleration and jerk of the
// tool frame origin, expressed in the axes of the tool frame itself, R(q)^T v,
// R(q)^T a and R(q)^T j, rather than in the world frame.
//
// vegam's ToolVelocity, ToolAcceleration and ToolJerk constraints take the
// tool kinematics as a callback and bound selected components. With these
// callbacks, the components are along the tool's own axes: with a welding
// torch frame whose x axis runs along the seam, x is the travel speed and y
// the weave, whatever the direction of the seam in the cell. No new
// constraint class is needed: R(q) depends on q only, so R^T v stays linear
// in qd, R^T a affine in qdd and R^T j affine in qddd, as those classes
// require.
//
// The derivatives come from a third-order Taylor expansion (jets) through
// the joints of a RobotModel, from its base to its tool frame.
#ifndef VEGAM_DEMOS_EXT_TOOL_FRAME_HPP
#define VEGAM_DEMOS_EXT_TOOL_FRAME_HPP

#include <Eigen/Dense>

#include <array>
#include <cmath>

#include "robot_model.hpp"

namespace vegam_ext {

namespace detail {

// Truncated Taylor series c0 + c1 t + c2 t^2 + c3 t^3.
struct Jet {
  std::array<double, 4> c{};
  Jet() = default;
  explicit Jet(double v) { c[0] = v; }
};
inline Jet operator+(const Jet& a, const Jet& b) {
  Jet r;
  for (int k = 0; k < 4; ++k) r.c[k] = a.c[k] + b.c[k];
  return r;
}
inline Jet operator*(double s, const Jet& a) {
  Jet r;
  for (int k = 0; k < 4; ++k) r.c[k] = s * a.c[k];
  return r;
}
inline Jet operator*(const Jet& a, const Jet& b) {
  Jet r;
  for (int i = 0; i < 4; ++i)
    for (int j = 0; i + j < 4; ++j) r.c[i + j] += a.c[i] * b.c[j];
  return r;
}
// sin and cos of x = x0 + h: sin x0 cos h + cos x0 sin h, with h^4 = 0.
inline void sinCos(const Jet& x, Jet& s, Jet& c) {
  const double s0 = std::sin(x.c[0]), c0 = std::cos(x.c[0]);
  Jet h = x;
  h.c[0] = 0;
  const Jet h2 = h * h, h3 = h2 * h;
  const Jet sh = h + (-1.0 / 6.0) * h3, ch = Jet(1.0) + (-0.5) * h2;
  s = s0 * ch + c0 * sh;
  c = c0 * ch + (-s0) * sh;
}

using JetMat3 = std::array<std::array<Jet, 3>, 3>;
using JetVec3 = std::array<Jet, 3>;

}  // namespace detail

class ToolFrameKinematics {
 public:
  explicit ToolFrameKinematics(const RobotModel& model) : m_model(model) {}

  const RobotModel& model() const { return m_model; }

  // Taylor jets of the tool frame's rotation R(q(t)) and origin p(q(t))
  // about t = 0 for joint jets q + qd t + qdd t^2 / 2 + qddd t^3 / 6.
  void poseJets(const VectorX& q, const VectorX& qd, const VectorX& qdd, const VectorX& qddd,
                detail::JetMat3& R, detail::JetVec3& p) const {
    using detail::Jet;
    const int n = m_model.dof();
    if (q.size() != n || qd.size() != n || qdd.size() != n || qddd.size() != n)
      throw std::invalid_argument("tool frame: joint arrays must have one value per joint");
    R = detail::JetMat3{};
    p = detail::JetVec3{};
    for (int r = 0; r < 3; ++r) R[r][r] = Jet(1.0);
    for (int i = 0; i < n; ++i) {
      applyConst(R, p, m_model.jointOrigin(i));
      Jet x;
      x.c = {q[i], qd[i], 0.5 * qdd[i], qddd[i] / 6.0};
      const Vec3& a = m_model.jointAxis(i);
      if (m_model.isRevolute(i)) {
        // Rodrigues: I + sin K + (1 - cos) K^2.
        Jet s, c;
        detail::sinCos(x, s, c);
        const Jet omc = Jet(1.0) + (-1.0) * c;
        Mat3 K;
        K << 0, -a[2], a[1], a[2], 0, -a[0], -a[1], a[0], 0;
        const Mat3 K2 = K * K;
        detail::JetMat3 rot;
        for (int r = 0; r < 3; ++r)
          for (int k = 0; k < 3; ++k) rot[r][k] = Jet(r == k ? 1.0 : 0.0) + K(r, k) * s + K2(r, k) * omc;
        R = mul(R, rot);
      } else {
        for (int r = 0; r < 3; ++r)
          for (int k = 0; k < 3; ++k) p[r] = p[r] + a[k] * (R[r][k] * x);
      }
    }
    applyConst(R, p, m_model.toolOffset());
  }

  // Tool frame origin in the world (3 values), then its velocity,
  // acceleration and jerk in the tool frame axes (3 each).
  void derivatives(const VectorX& q, const VectorX& qd, const VectorX& qdd, const VectorX& qddd,
                   double out[12]) const {
    detail::JetMat3 R;
    detail::JetVec3 p;
    poseJets(q, qd, qdd, qddd, R, p);
    Mat3 R0;
    for (int r = 0; r < 3; ++r)
      for (int k = 0; k < 3; ++k) R0(r, k) = R[r][k].c[0];
    Vec3 v, acc, jerk;
    for (int r = 0; r < 3; ++r) {
      out[r] = p[r].c[0];
      v[r] = p[r].c[1];
      acc[r] = 2 * p[r].c[2];
      jerk[r] = 6 * p[r].c[3];
    }
    const Vec3 vt = R0.transpose() * v, at = R0.transpose() * acc, jt = R0.transpose() * jerk;
    for (int r = 0; r < 3; ++r) {
      out[3 + r] = vt[r];
      out[6 + r] = at[r];
      out[9 + r] = jt[r];
    }
  }

  VectorX velocity(const VectorX& q, const VectorX& qd) const {
    const VectorX z = VectorX::Zero(q.size());
    double o[12];
    derivatives(q, qd, z, z, o);
    return Eigen::Map<const VectorX>(o + 3, 3);
  }
  VectorX acceleration(const VectorX& q, const VectorX& qd, const VectorX& qdd) const {
    double o[12];
    derivatives(q, qd, qdd, VectorX::Zero(q.size()), o);
    return Eigen::Map<const VectorX>(o + 6, 3);
  }
  VectorX jerk(const VectorX& q, const VectorX& qd, const VectorX& qdd, const VectorX& qddd) const {
    double o[12];
    derivatives(q, qd, qdd, qddd, o);
    return Eigen::Map<const VectorX>(o + 9, 3);
  }

 private:
  // p += R X.p ; R = R X.R
  static void applyConst(detail::JetMat3& R, detail::JetVec3& p, const Transform& X) {
    for (int r = 0; r < 3; ++r)
      for (int k = 0; k < 3; ++k) p[r] = p[r] + X.p[k] * R[r][k];
    detail::JetMat3 C;
    for (int r = 0; r < 3; ++r)
      for (int c = 0; c < 3; ++c)
        for (int k = 0; k < 3; ++k) C[r][c] = C[r][c] + X.R(k, c) * R[r][k];
    R = C;
  }
  static detail::JetMat3 mul(const detail::JetMat3& A, const detail::JetMat3& B) {
    detail::JetMat3 C;
    for (int r = 0; r < 3; ++r)
      for (int c = 0; c < 3; ++c)
        for (int k = 0; k < 3; ++k) C[r][c] = C[r][c] + A[r][k] * B[k][c];
    return C;
  }

  RobotModel m_model;
};

}  // namespace vegam_ext

#endif
