// Image-space velocity constraint: a camera on the robot's tool frame looks
// at fixed points in the world, and the speed at which each point moves
// across the image is bounded, |d/dt pi(p_c)| <= limit [px/s].
//
// Motion blur is the distance a point travels on the sensor during the
// exposure, so a blur budget of b pixels at an exposure of T seconds is a
// pixel speed limit of b / T. That speed depends on how far the target is
// and on the camera's rotation, not only on the speed of the camera: a turn
// of w rad/s moves the image by about f w pixels per second even with the
// camera standing still.
//
// Pinhole model: the camera frame is the model's tool frame, z along the
// optical axis, x to the right of the image (u) and y down (v). A world
// point P is at p_c = R(q)^T (P - o(q)) in the camera frame and at
//
//   u = fx X / Z + cx,  v = fy Y / Z + cy
//
// in the image. Its pixel velocity is linear in the joint velocities,
// J(q) qd, through d/dt p_c = Rdot^T (P - o) - R^T odot, so along a path it
// is J(q) q'(s) s': an exact upper bound on s'^2 at every gridpoint, as for
// vegam's ToolVelocityNorm. The constraint only has an xbound; each point
// gets the largest s' at which its pixel speed meets the limit, and the
// smallest over the points is the bound.
#ifndef VEGAM_DEMOS_EXT_IMAGE_VELOCITY_HPP
#define VEGAM_DEMOS_EXT_IMAGE_VELOCITY_HPP

#include <Eigen/Dense>

#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <stdexcept>
#include <utility>
#include <vector>
#include <vegam/constraint.hpp>
#include <vegam/constraint/limit_functions.hpp>
#include <vegam/geometric_path.hpp>

#include "robot_model.hpp"
#include "tool_frame.hpp"

namespace vegam_ext {

// A pinhole camera on the tool frame of a robot model.
class PinholeCamera {
 public:
  // Points closer to the image plane than this (m), or behind it, are not
  // imaged: they are left out of the constraint.
  static constexpr double kMinDepth = 1e-3;

  PinholeCamera(const RobotModel& model, double fx, double fy, double cx, double cy)
      : m_frame(model), m_fx(fx), m_fy(fy), m_cx(cx), m_cy(cy) {
    if (!(fx > 0) || !(fy > 0)) throw std::invalid_argument("Camera: fx and fy must be positive");
  }

  const RobotModel& model() const { return m_frame.model(); }
  double fx() const { return m_fx; }
  double fy() const { return m_fy; }
  double cx() const { return m_cx; }
  double cy() const { return m_cy; }

  // Per point: u, v (px), du/dt, dv/dt (px/s) and depth Z (m). Points behind
  // the camera have Z <= kMinDepth and NaN for the rest.
  void project(const VectorX& q, const VectorX& qd, const std::vector<Vec3>& points, double* out) const {
    const VectorX z = VectorX::Zero(q.size());
    detail::JetMat3 R;
    detail::JetVec3 o;
    m_frame.poseJets(q, qd, z, z, R, o);
    Mat3 R0, R1;
    Vec3 o0, o1;
    for (int r = 0; r < 3; ++r) {
      o0[r] = o[r].c[0];
      o1[r] = o[r].c[1];
      for (int k = 0; k < 3; ++k) {
        R0(r, k) = R[r][k].c[0];
        R1(r, k) = R[r][k].c[1];
      }
    }
    for (std::size_t k = 0; k < points.size(); ++k) {
      const Vec3 d = points[k] - o0;
      const Vec3 pc = R0.transpose() * d;
      const Vec3 vc = R1.transpose() * d - R0.transpose() * o1;
      double* row = out + 5 * k;
      row[4] = pc[2];
      if (pc[2] <= kMinDepth) {
        row[0] = row[1] = row[2] = row[3] = std::numeric_limits<double>::quiet_NaN();
        continue;
      }
      const double iz = 1.0 / pc[2];
      row[0] = m_fx * pc[0] * iz + m_cx;
      row[1] = m_fy * pc[1] * iz + m_cy;
      row[2] = m_fx * (vc[0] * pc[2] - pc[0] * vc[2]) * iz * iz;
      row[3] = m_fy * (vc[1] * pc[2] - pc[1] * vc[2]) * iz * iz;
    }
  }

  // Largest pixel speed over the points in front of the camera (0 if none).
  double maxPixelSpeed(const VectorX& q, const VectorX& qd, const std::vector<Vec3>& points) const {
    std::vector<double> buf(5 * points.size());
    project(q, qd, points, buf.data());
    double m = 0;
    for (std::size_t k = 0; k < points.size(); ++k)
      if (buf[5 * k + 4] > kMinDepth) m = std::max(m, std::hypot(buf[5 * k + 2], buf[5 * k + 3]));
    return m;
  }

 private:
  ToolFrameKinematics m_frame;
  double m_fx, m_fy, m_cx, m_cy;
};

class ImageVelocity : public vegam::LinearConstraint {
 public:
  using CameraPtr = std::shared_ptr<const PinholeCamera>;

  // `limit` px/s on the image speed of every point; `scale(s)` multiplies it
  // along the path (null: constant).
  ImageVelocity(CameraPtr camera, std::vector<Vec3> points, double limit,
                vegam::constraint::ScalarLimitFn scale = nullptr)
      : LinearConstraint(0, 0, true, false, true),
        m_camera(std::move(camera)),
        m_points(std::move(points)),
        m_limit(limit),
        m_scale(std::move(scale)) {
    if (!m_camera) throw std::invalid_argument("ImageVelocity: camera is null");
    if (m_points.empty()) throw std::invalid_argument("ImageVelocity: no target points");
    if (!(limit > 0)) throw std::invalid_argument("ImageVelocity: the limit must be positive");
  }

  bool isPositionDependent() const override { return static_cast<bool>(m_scale); }

  double limitAt(double s) const {
    if (!m_scale) return m_limit;
    const double k = m_scale(s);
    if (!(k >= 0)) throw std::invalid_argument("ImageVelocity: the scale must be non-negative");
    return m_limit * k;
  }

  void limitRatios(const Eigen::Ref<const vegam::Vector>& s, const Eigen::Ref<const vegam::Matrix>& q,
                   const Eigen::Ref<const vegam::Matrix>& qd, const Eigen::Ref<const vegam::Matrix>&,
                   const Eigen::Ref<const vegam::Matrix>&, vegam::Matrix& ratios) const override {
    ratios.resize(1, s.size());
    for (Eigen::Index i = 0; i < s.size(); ++i) {
      const double lim = limitAt(s[i]);
      const double v = m_camera->maxPixelSpeed(q.col(i), qd.col(i), m_points);
      ratios(0, i) = lim > 0 ? v / lim : (v > 0 ? std::numeric_limits<double>::infinity() : 0.0);
    }
  }

  std::ostream& print(std::ostream& os) const override {
    os << "ImageVelocity (" << m_points.size() << " points)\n";
    return LinearConstraint::print(os);
  }

 protected:
  void computeParamsImpl(const vegam::GeometricPath& path, const vegam::Vector& gridpoints,
                         vegam::Vectors&, vegam::Vectors&, vegam::Vectors&, vegam::Matrices&,
                         vegam::Vectors&, vegam::Bounds&, vegam::Bounds& xbound) const override {
    if (path.dof() != m_camera->model().dof())
      throw std::invalid_argument("ImageVelocity: the path and the robot model have different dof");
    const vegam::Vectors qs = path.eval(gridpoints, 0), dqs = path.eval(gridpoints, 1);
    const double inf = std::numeric_limits<double>::infinity();
    for (std::size_t i = 0; i < qs.size(); ++i) {
      // Pixel speed per unit of s' (pixel velocity is linear in qd).
      const double w = m_camera->maxPixelSpeed(qs[i], dqs[i], m_points);
      const double lim = limitAt(gridpoints[static_cast<Eigen::Index>(i)]);
      const double sdmax = w > 0 ? lim / w : inf;
      xbound[i] << 0, sdmax * sdmax;
    }
  }

 private:
  CameraPtr m_camera;
  std::vector<Vec3> m_points;
  double m_limit;
  vegam::constraint::ScalarLimitFn m_scale;
};

}  // namespace vegam_ext

#endif
