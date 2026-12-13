// Rigid-body model of a serial robot for the vegam demos: URDF joint origins,
// axes and link inertials, with fixed links lumped into their parent, a
// payload on the tool frame, and recursive Newton-Euler inverse dynamics.
//
// Plain C++ and Eigen (no Emscripten): module.cpp binds it to JavaScript.
//
// Frames follow the URDF: joint i has a fixed origin (xyz, rpy) in the frame
// of its parent link, then moves about (revolute) or along (prismatic) its
// unit axis. Each moving joint starts a body; fixed joints after it only add
// a transform, and the inertials of their links are added to that body.
// Inertials before the first moving joint belong to the base and are ignored.
// The tool frame is the frame after the last joint added (moving or fixed).
#ifndef VEGAM_DEMOS_EXT_ROBOT_MODEL_HPP
#define VEGAM_DEMOS_EXT_ROBOT_MODEL_HPP

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <stdexcept>
#include <string>
#include <vector>

namespace vegam_ext {

using Vec3 = Eigen::Vector3d;
using Mat3 = Eigen::Matrix3d;
using VectorX = Eigen::VectorXd;
using MatrixX = Eigen::MatrixXd;

inline Mat3 rpyToMatrix(const Vec3& rpy) {
  return (Eigen::AngleAxisd(rpy[2], Vec3::UnitZ()) * Eigen::AngleAxisd(rpy[1], Vec3::UnitY()) *
          Eigen::AngleAxisd(rpy[0], Vec3::UnitX()))
      .toRotationMatrix();
}

// Rigid transform x_parent = R x_child + p.
struct Transform {
  Mat3 R = Mat3::Identity();
  Vec3 p = Vec3::Zero();
  Transform() = default;
  Transform(const Mat3& r, const Vec3& t) : R(r), p(t) {}
  static Transform fromXyzRpy(const Vec3& xyz, const Vec3& rpy) {
    return Transform(rpyToMatrix(rpy), xyz);
  }
  Transform operator*(const Transform& o) const { return Transform(R * o.R, R * o.p + p); }
};

// Mass properties of a body about the origin of its frame: mass m, first
// moment h = m c (c the centre of mass) and rotational inertia Io about the
// frame origin.
struct Inertia {
  double m = 0;
  Vec3 h = Vec3::Zero();
  Mat3 Io = Mat3::Zero();

  // From URDF <inertial>: mass, centre of mass `com` and the inertia tensor
  // `Ic` about the centre of mass, in a frame rotated by `Rc` from the link
  // frame.
  static Inertia fromCom(double mass, const Vec3& com, const Mat3& Rc, const Mat3& Ic) {
    if (!(mass >= 0)) throw std::invalid_argument("mass must be non-negative");
    Inertia I;
    I.m = mass;
    I.h = mass * com;
    // Parallel axis: Io = R Ic R^T + m (|c|^2 1 - c c^T).
    I.Io = Rc * Ic * Rc.transpose() + mass * (com.squaredNorm() * Mat3::Identity() - com * com.transpose());
    return I;
  }

  // The same body seen from a parent frame, x_parent = X.R x + X.p.
  Inertia transformed(const Transform& X) const {
    Inertia o;
    o.m = m;
    const Vec3 c = m > 0 ? Vec3(h / m) : Vec3::Zero();
    // Inertia about the centre of mass, then the parallel axis about the new origin.
    const Mat3 Ic = Io - m * (c.squaredNorm() * Mat3::Identity() - c * c.transpose());
    const Vec3 cp = X.R * c + X.p;
    o.h = m * cp;
    o.Io = X.R * Ic * X.R.transpose() + m * (cp.squaredNorm() * Mat3::Identity() - cp * cp.transpose());
    return o;
  }

  Inertia& operator+=(const Inertia& o) {
    m += o.m;
    h += o.h;
    Io += o.Io;
    return *this;
  }

  // Wrench (force f, moment n about the frame origin) that produces the
  // motion: angular velocity w, angular acceleration wd and linear
  // acceleration a of the frame origin, all in this frame.
  void wrench(const Vec3& w, const Vec3& wd, const Vec3& a, Vec3& f, Vec3& n) const {
    f = m * a + wd.cross(h) + w.cross(w.cross(h));
    n = Io * wd + w.cross(Io * w) + h.cross(a);
  }
};

// Symmetric inertia tensor from the URDF order ixx ixy ixz iyy iyz izz.
inline Mat3 inertiaTensor(const double v[6]) {
  Mat3 I;
  I << v[0], v[1], v[2], v[1], v[3], v[4], v[2], v[4], v[5];
  return I;
}

// Motion of a frame, expressed in that frame. `a` is the acceleration of the
// frame origin minus gravity, so that Inertia::wrench includes the weight.
struct FrameMotion {
  Vec3 w = Vec3::Zero(), wd = Vec3::Zero(), a = Vec3::Zero();
};

class RobotModel {
 public:
  enum class JointType { Fixed, Revolute, Prismatic };

  // Adds a joint with its origin (in the frame of the previous link) and the
  // inertial of its child link (optional). `axis` is ignored for fixed joints.
  void addJoint(JointType type, const Transform& origin, const Vec3& axis,
                const Inertia* childInertial) {
    if (type == JointType::Fixed) {
      m_pending = m_pending * origin;
      if (childInertial && !m_bodies.empty()) m_bodies.back().link += childInertial->transformed(m_pending);
      return;
    }
    if (!(axis.norm() > 0)) throw std::invalid_argument("axis must be non-zero");
    Body b;
    b.type = type;
    b.origin = m_pending * origin;
    b.axis = axis.normalized();
    if (childInertial) b.link = *childInertial;
    m_bodies.push_back(b);
    m_pending = Transform();
  }

  int dof() const { return static_cast<int>(m_bodies.size()); }

  // Payload on the tool frame: mass, centre of mass `com` (tool frame) and
  // inertia tensor `Ic` about the centre of mass (tool frame axes).
  void setPayload(double mass, const Vec3& com, const Mat3& Ic) {
    if (!(mass >= 0)) throw std::invalid_argument("payload mass must be non-negative");
    m_payload = Inertia::fromCom(mass, com, Mat3::Identity(), Ic);
  }
  const Inertia& payload() const { return m_payload; }

  void setGravity(const Vec3& g) { m_gravity = g; }
  const Vec3& gravity() const { return m_gravity; }

  // Fixed transform from the last body to the tool frame.
  const Transform& toolOffset() const { return m_pending; }

  // Inverse dynamics by recursive Newton-Euler: the joint torques (forces for
  // prismatic joints) for joint positions q, velocities qd and accelerations
  // qdd, with gravity and the payload, without friction.
  void inverseDynamics(const VectorX& q, const VectorX& qd, const VectorX& qdd, VectorX& tau) const {
    const int n = dof();
    checkSize(q, "q");
    checkSize(qd, "qd");
    checkSize(qdd, "qdd");
    std::vector<Mat3> R(n);
    std::vector<Vec3> p(n), f(n), t(n);
    FrameMotion m;
    m.a = -m_gravity;
    for (int i = 0; i < n; ++i) {
      const Body& b = m_bodies[i];
      const Transform X = jointTransform(i, q[i]);
      R[i] = X.R;
      p[i] = X.p;
      m = childMotion(m, X, b, qd[i], qdd[i]);
      bodyInertia(i).wrench(m.w, m.wd, m.a, f[i], t[i]);
    }
    tau.resize(n);
    for (int i = n - 1; i >= 0; --i) {
      if (i + 1 < n) {
        const Vec3 fc = R[i + 1] * f[i + 1];
        f[i] += fc;
        t[i] += R[i + 1] * t[i + 1] + p[i + 1].cross(fc);
      }
      tau[i] = m_bodies[i].type == JointType::Revolute ? m_bodies[i].axis.dot(t[i])
                                                       : m_bodies[i].axis.dot(f[i]);
    }
  }

  VectorX inverseDynamics(const VectorX& q, const VectorX& qd, const VectorX& qdd) const {
    VectorX tau;
    inverseDynamics(q, qd, qdd, tau);
    return tau;
  }

  // Joint-space mass matrix M(q), column j = ID(q, 0, e_j) - ID(q, 0, 0).
  MatrixX massMatrix(const VectorX& q) const {
    const int n = dof();
    const VectorX z = VectorX::Zero(n);
    RobotModel noGravity = *this;
    noGravity.m_gravity.setZero();
    MatrixX M(n, n);
    VectorX e = z, tau;
    for (int j = 0; j < n; ++j) {
      e.setZero();
      e[j] = 1;
      noGravity.inverseDynamics(q, z, e, tau);
      M.col(j) = tau;
    }
    return M;
  }

  // Tool frame pose in the base frame.
  Transform toolPose(const VectorX& q) const {
    checkSize(q, "q");
    Transform T;
    for (int i = 0; i < dof(); ++i) T = T * jointTransform(i, q[i]);
    return T * m_pending;
  }

  // Translational Jacobian at the tool origin, expressed in world axes.
  MatrixX toolJacobian(const VectorX& q) const {
    const Vec3 tip = toolPose(q).p;
    MatrixX J(3, dof());
    Transform parent;
    for (int i = 0; i < dof(); ++i) {
      const Body& body = m_bodies[i];
      const Transform joint = parent * body.origin;
      const Vec3 axis = joint.R * body.axis;
      if (body.type == JointType::Revolute) J.col(i) = axis.cross(tip - joint.p);
      else J.col(i) = axis;
      parent = parent * jointTransform(i, q[i]);
    }
    return J;
  }

  // 6xN spatial Jacobian at the tool origin in world axes (linear, angular).
  MatrixX toolSpatialJacobian(const VectorX& q) const {
    const Vec3 tip = toolPose(q).p;
    MatrixX J(6, dof());
    Transform parent;
    for (int i = 0; i < dof(); ++i) {
      const Body& body = m_bodies[i];
      const Transform joint = parent * body.origin;
      const Vec3 axis = joint.R * body.axis;
      if (body.type == JointType::Revolute) {
        J.col(i).head<3>() = axis.cross(tip - joint.p);
        J.col(i).tail<3>() = axis;
      } else {
        J.col(i).head<3>() = axis;
        J.col(i).tail<3>().setZero();
      }
      parent = parent * jointTransform(i, q[i]);
    }
    return J;
  }

  // Joint torques J^T F required to exert a tool-frame wrench (force, moment)
  // at the tool origin against the workpiece.
  VectorX wrenchTorque(const VectorX& q, const Vec3& forceTool, const Vec3& momentTool) const {
    const Mat3 R = toolPose(q).R;
    Eigen::Matrix<double, 6, 1> wrench;
    wrench.head<3>() = R * forceTool;
    wrench.tail<3>() = R * momentTool;
    return toolSpatialJacobian(q).transpose() * wrench;
  }

  // Motion of the tool frame (in the tool frame), with the acceleration of
  // its origin minus gravity.
  FrameMotion toolMotion(const VectorX& q, const VectorX& qd, const VectorX& qdd) const {
    checkSize(q, "q");
    checkSize(qd, "qd");
    checkSize(qdd, "qdd");
    FrameMotion m;
    m.a = -m_gravity;
    for (int i = 0; i < dof(); ++i) m = childMotion(m, jointTransform(i, q[i]), m_bodies[i], qd[i], qdd[i]);
    return frameMotion(m, m_pending);
  }

  // Joint i: its origin in the previous body frame (fixed transforms before
  // it included), unit axis, and whether it is revolute (else prismatic).
  const Transform& jointOrigin(int i) const { return m_bodies.at(i).origin; }
  const Vec3& jointAxis(int i) const { return m_bodies.at(i).axis; }
  bool isRevolute(int i) const { return m_bodies.at(i).type == JointType::Revolute; }

  // Motion of a frame rigidly attached at X (child in parent) to a frame with motion m.
  static FrameMotion frameMotion(const FrameMotion& m, const Transform& X) {
    FrameMotion c;
    const Mat3 Rt = X.R.transpose();
    c.w = Rt * m.w;
    c.wd = Rt * m.wd;
    c.a = Rt * (m.a + m.wd.cross(X.p) + m.w.cross(m.w.cross(X.p)));
    return c;
  }

 private:
  struct Body {
    JointType type = JointType::Revolute;
    Transform origin;  // joint origin in the parent body frame
    Vec3 axis = Vec3::UnitZ();
    Inertia link;      // lumped link inertials, in this body frame
  };

  void checkSize(const VectorX& v, const char* name) const {
    if (v.size() != dof())
      throw std::invalid_argument(std::string("RobotModel: ") + name + " must have " +
                                  std::to_string(dof()) + " values");
  }

  Transform jointTransform(int i, double qi) const {
    const Body& b = m_bodies[i];
    if (b.type == JointType::Revolute)
      return b.origin * Transform(Eigen::AngleAxisd(qi, b.axis).toRotationMatrix(), Vec3::Zero());
    return b.origin * Transform(Mat3::Identity(), b.axis * qi);
  }

  // Motion of body i from the motion m of its parent, through the joint
  // transform X (body i in parent).
  static FrameMotion childMotion(const FrameMotion& m, const Transform& X, const Body& b, double qd,
                                 double qdd) {
    FrameMotion c = frameMotion(m, X);
    if (b.type == JointType::Revolute) {
      const Vec3 w0 = c.w;
      c.w += b.axis * qd;
      c.wd += b.axis * qdd + w0.cross(b.axis * qd);
    } else {
      c.a += b.axis * qdd + 2 * c.w.cross(b.axis * qd);
    }
    return c;
  }

  Inertia bodyInertia(int i) const {
    if (i + 1 < dof() || m_payload.m == 0) return m_bodies[i].link;
    Inertia I = m_bodies[i].link;
    I += m_payload.transformed(m_pending);
    return I;
  }

  std::vector<Body> m_bodies;
  Transform m_pending;  // fixed transforms after the last body
  Inertia m_payload;
  Vec3 m_gravity = Vec3(0, 0, -9.81);
};

}  // namespace vegam_ext

#endif
