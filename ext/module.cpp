// The vegam WebAssembly module of the demos: vegam's own bindings plus the
// extensions in this directory (RNEA dynamics, joint torque limits, suction
// grip, tool-frame limits, image-space velocity, tray friction and cutter deflection).
//
// vegam's bindings/wasm.cpp is compiled unchanged, as part of this
// translation unit, so the existing JavaScript API (Path, Constraints,
// SerialChain, plan) stays the same. Including it here also makes its
// internal helpers (ConstraintsJS, toVector, piecewiseLinear, the error
// wrapper G) visible to the extension: they live in an anonymous namespace,
// which is per translation unit. The extension only uses vegam's public C++
// API: built-in constraints with callbacks and LinearConstraint subclasses.
// See README.md.
#include "bindings/wasm.cpp"  // NOLINT(bugprone-suspicious-include)

#include "robot_model.hpp"
#include "suction_grip.hpp"
#include "tool_frame.hpp"
#include "image_velocity.hpp"
#include "tray_friction.hpp"
#include "tool_deflection.hpp"
#include "process_wrench.hpp"

namespace {

using vegam_ext::Inertia;
using vegam_ext::Mat3;
using vegam_ext::RobotModel;
using vegam_ext::Transform;
using vegam_ext::Vec3;
using RobotModelPtr = std::shared_ptr<RobotModel>;

bool isSet(const em::val& v) { return !v.isUndefined() && !v.isNull(); }

Vec3 toVec3(const em::val& v, const char* name, const Vec3& fallback = Vec3::Zero()) {
  if (!isSet(v)) return fallback;
  const std::vector<double> x = toDoubles(v);
  if (x.size() != 3) throw std::invalid_argument(std::string(name) + " must have 3 values");
  return Vec3(x[0], x[1], x[2]);
}

// Inertia tensor from 6 values (ixx ixy ixz iyy iyz izz) or 3 (diagonal).
Mat3 toInertiaTensor(const em::val& v, const char* name) {
  if (!isSet(v)) return Mat3::Zero();
  const std::vector<double> x = toDoubles(v);
  if (x.size() == 3) return Vec3(x[0], x[1], x[2]).asDiagonal();
  if (x.size() != 6) throw std::invalid_argument(std::string(name) + " must have 6 values (ixx ixy ixz iyy iyz izz)");
  return vegam_ext::inertiaTensor(x.data());
}

// A value per joint from a number (the same for every joint) or an array.
Vector perJoint(const em::val& v, int dof, const char* name) {
  if (!isSet(v)) return Vector();
  Vector x = toVector(v);
  if (x.size() == 1 && dof > 1) x = Vector::Constant(dof, x[0]);
  if (x.size() != dof)
    throw std::invalid_argument(std::string(name) + " must have one value per joint");
  return x;
}

// ---------------------------------------------------------------------------
// RobotModel.

// Adds a joint: type 0 fixed, 1 revolute, 2 prismatic. `inertial` is the
// URDF <inertial> of the child link: { mass, xyz, rpy, inertia }.
void addJoint(RobotModel& model, int type, const em::val& xyz, const em::val& rpy,
              const em::val& axis, const em::val& inertial) {
  if (type < 0 || type > 2) throw std::invalid_argument("joint type must be 0, 1 or 2");
  const Transform origin = Transform::fromXyzRpy(toVec3(xyz, "xyz"), toVec3(rpy, "rpy"));
  Inertia I;
  if (isSet(inertial)) {
    const double mass = isSet(inertial["mass"]) ? inertial["mass"].as<double>() : 0.0;
    I = Inertia::fromCom(mass, toVec3(inertial["xyz"], "inertial xyz"),
                         vegam_ext::rpyToMatrix(toVec3(inertial["rpy"], "inertial rpy")),
                         toInertiaTensor(inertial["inertia"], "inertia"));
  }
  const auto t = static_cast<RobotModel::JointType>(type);
  model.addJoint(t, origin, type == 0 ? Vec3::UnitZ() : toVec3(axis, "axis"), isSet(inertial) ? &I : nullptr);
}

void setPayload(RobotModel& model, double mass, const em::val& com, const em::val& inertia) {
  model.setPayload(mass, toVec3(com, "com"), toInertiaTensor(inertia, "payload inertia"));
}

em::val payload(const RobotModel& model) {
  const Inertia& p = model.payload();
  em::val out = em::val::object();
  out.set("mass", p.m);
  const Vec3 c = p.m > 0 ? Vec3(p.h / p.m) : Vec3::Zero();
  out.set("com", toFloat64Array(std::vector<double>{c[0], c[1], c[2]}));
  return out;
}

void setGravity(RobotModel& model, const em::val& g) { model.setGravity(toVec3(g, "gravity")); }

em::val gravity(const RobotModel& model) {
  const Vec3& g = model.gravity();
  return toFloat64Array(std::vector<double>{g[0], g[1], g[2]});
}

int modelDof(const RobotModel& model) { return model.dof(); }

// Joint torques for one or many samples (flat arrays, dof values per sample).
em::val inverseDynamics(const RobotModel& model, const em::val& q, const em::val& qd,
                        const em::val& qdd) {
  const int n = model.dof();
  const Vectors Q = toRows(q, n), QD = toRows(qd, n), QDD = toRows(qdd, n);
  if (QD.size() != Q.size() || QDD.size() != Q.size())
    throw std::invalid_argument("inverseDynamics: arrays of different lengths");
  std::vector<double> out(Q.size() * static_cast<std::size_t>(n));
  Vector tau;
  for (std::size_t k = 0; k < Q.size(); ++k) {
    model.inverseDynamics(Q[k], QD[k], QDD[k], tau);
    std::copy(tau.data(), tau.data() + n, out.begin() + static_cast<std::ptrdiff_t>(k * n));
  }
  return toFloat64Array(out);
}

// M(q), row-major.
em::val massMatrix(const RobotModel& model, const em::val& q) {
  const Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor> M =
      model.massMatrix(toVector(q));
  return toFloat64Array(M.data(), static_cast<std::size_t>(M.size()));
}

// Tool frame pose, 4x4 column-major (as three.js Matrix4.fromArray).
em::val toolPose(const RobotModel& model, const em::val& q) {
  const Transform T = model.toolPose(toVector(q));
  std::vector<double> m(16, 0.0);
  for (int c = 0; c < 3; ++c)
    for (int r = 0; r < 3; ++r) m[c * 4 + r] = T.R(r, c);
  for (int r = 0; r < 3; ++r) m[12 + r] = T.p[r];
  m[15] = 1;
  return toFloat64Array(m);
}

// Joint torques J^T F for one or many samples (flat q, dof per sample), given a
// tool-frame force (3) and optional moment (3), optionally scaled per sample.
em::val wrenchTorque(const RobotModel& model, const em::val& q, const em::val& force,
                     const em::val& moment, const em::val& engagement) {
  const int n = model.dof();
  const Vectors Q = toRows(q, n);
  const Vec3 f = toVec3(force, "force");
  const Vec3 m = toVec3(moment, "moment");
  const Vector E = perJoint(engagement, static_cast<int>(Q.size()), "engagement");
  std::vector<double> out(Q.size() * static_cast<std::size_t>(n), 0.0);
  for (std::size_t k = 0; k < Q.size(); ++k) {
    const double w = E.size() ? E[static_cast<Eigen::Index>(k)] : 1.0;
    if (w == 0) continue;
    const Vector tau = w * model.wrenchTorque(Q[k], f, m);
    std::copy(tau.data(), tau.data() + n, out.begin() + static_cast<std::ptrdiff_t>(k * n));
  }
  return toFloat64Array(out);
}

// ---------------------------------------------------------------------------
// Constraints. Each takes a copy of the model, so a later setPayload() does
// not change a constraint that was already added.

// (lower, upper): `limit` is one value per joint (symmetric) or [lower, upper]
// with one value per joint each.
void torqueBounds(const em::val& limit, int dof, Vector& lower, Vector& upper) {
  const bool pair = em::val::global("Array").call<bool>("isArray", limit) &&
                    limit["length"].as<int>() == 2 && limit[0].typeOf().as<std::string>() == "object";
  if (pair) {
    lower = perJoint(limit[0], dof, "lower limit");
    upper = perJoint(limit[1], dof, "upper limit");
  } else {
    upper = perJoint(limit, dof, "limit");
    lower = -upper;
  }
}

std::function<Vector(const Vector&, const Vector&, const Vector&)> rnea(const RobotModel& model) {
  auto copy = std::make_shared<const RobotModel>(model);
  return [copy](const Vector& q, const Vector& qd, const Vector& qdd) {
    return copy->inverseDynamics(q, qd, qdd);
  };
}

// Torque limits of `model` from `limit` (see torqueBounds), scaled by `scale`.
constraint::Limits torqueLimits(const em::val& limit, int dof, const em::val& scale) {
  Vector lower, upper;
  torqueBounds(limit, dof, lower, upper);
  const constraint::Limits limits(lower, upper);
  auto fn = piecewiseLinear(scale);
  return fn ? limits.scaled(fn) : limits;
}

// jointTorque(model, limit, scale). Friction is not modeled: leave headroom for it in `limit`.
void jointTorque(ConstraintsJS& limits, const RobotModelPtr& model, const em::val& limit,
                 const em::val& scale) {
  if (!model) throw std::invalid_argument("jointTorque: model is null");
  limits.items.push_back(
      std::make_shared<constraint::JointTorque>(rnea(*model), torqueLimits(limit, model->dof(), scale)));
}

// jointTorqueRate(model, limit, scale): d(tau)/dt of the same RNEA,
// differentiated by vegam with finite differences. Third order (TOPPRA3).
void jointTorqueRate(ConstraintsJS& limits, const RobotModelPtr& model, const em::val& limit,
                     const em::val& scale) {
  if (!model) throw std::invalid_argument("jointTorqueRate: model is null");
  const constraint::JointTorqueRate::InverseDynamics id = rnea(*model);
  limits.items.push_back(
      std::make_shared<constraint::JointTorqueRate>(id, torqueLimits(limit, model->dof(), scale)));
}

// ---------------------------------------------------------------------------
// Suction grip: the robot model (copied, with its payload as the held
// object), cups [[x, y], ...] in the tool frame, per-cup pull and shear limits.

using vegam_ext::SuctionGripModel;
using SuctionGripPtr = std::shared_ptr<const SuctionGripModel>;

SuctionGripPtr makeSuctionGrip(const RobotModelPtr& model, const em::val& options) {
  if (!model) throw std::invalid_argument("SuctionGrip: model is null");
  if (!isSet(options)) throw std::invalid_argument("SuctionGrip: options { cups, pull, shear } are required");
  const std::vector<double> flat = toDoubles(options["cups"].call<em::val>("flat"));
  if (flat.size() % 2) throw std::invalid_argument("SuctionGrip: cups are [x, y] pairs");
  std::vector<Eigen::Vector2d> cups;
  for (std::size_t i = 0; i < flat.size(); i += 2) cups.emplace_back(flat[i], flat[i + 1]);
  return std::make_shared<const SuctionGripModel>(*model, std::move(cups),
                                                  options["pull"].as<double>(),
                                                  options["shear"].as<double>());
}

SuctionGripPtr newSuctionGrip(const RobotModelPtr& model, const em::val& options) {
  try {
    return makeSuctionGrip(model, options);
  } catch (const std::exception& e) {
    throwJsError(e.what());
  }
}

int gripCups(const SuctionGripModel& g) { return g.cups(); }

// Per sample: pull ratio of each cup, then shear ratio of each cup.
em::val gripRatios(const SuctionGripModel& g, const em::val& q, const em::val& qd, const em::val& qdd) {
  const int n = g.model().dof();
  const Vectors Q = toRows(q, n), QD = toRows(qd, n), QDD = toRows(qdd, n);
  if (QD.size() != Q.size() || QDD.size() != Q.size())
    throw std::invalid_argument("ratios: arrays of different lengths");
  std::vector<double> out;
  out.reserve(Q.size() * 2 * static_cast<std::size_t>(g.cups()));
  for (std::size_t k = 0; k < Q.size(); ++k) {
    const Vector r = g.ratios(Q[k], QD[k], QDD[k]);
    out.insert(out.end(), r.data(), r.data() + r.size());
  }
  return toFloat64Array(out);
}

// Per sample: force (3) and moment (3) of the gripper on the payload, tool frame.
em::val gripWrench(const SuctionGripModel& g, const em::val& q, const em::val& qd, const em::val& qdd) {
  const int n = g.model().dof();
  const Vectors Q = toRows(q, n), QD = toRows(qd, n), QDD = toRows(qdd, n);
  if (QD.size() != Q.size() || QDD.size() != Q.size())
    throw std::invalid_argument("wrench: arrays of different lengths");
  std::vector<double> out;
  for (std::size_t k = 0; k < Q.size(); ++k) {
    const auto w = g.wrench(Q[k], QD[k], QDD[k]);
    out.insert(out.end(), w.data(), w.data() + 6);
  }
  return toFloat64Array(out);
}

void suctionGrip(ConstraintsJS& limits, const SuctionGripPtr& grip, const em::val& scale) {
  if (!grip) throw std::invalid_argument("suctionGrip: grip is null");
  limits.items.push_back(std::make_shared<vegam_ext::SuctionGrip>(grip, piecewiseLinear(scale)));
}

// ---------------------------------------------------------------------------
// Tool-frame limits: vegam's ToolVelocity, ToolAcceleration and ToolJerk
// with callbacks that give the motion of the model's tool frame origin in
// the tool frame's own axes (tool_frame.hpp).

using vegam_ext::ToolFrameKinematics;
using ToolFramePtr = std::shared_ptr<const ToolFrameKinematics>;

// Per sample: tool frame origin (world), then its velocity, acceleration and
// jerk in the tool frame (12 values).
em::val toolFrameStates(const RobotModel& model, const em::val& q, const em::val& qd,
                        const em::val& qdd, const em::val& qddd) {
  const int n = model.dof();
  const Vectors Q = toRows(q, n), QD = toRows(qd, n), QDD = toRows(qdd, n), QDDD = toRows(qddd, n);
  if (QD.size() != Q.size() || QDD.size() != Q.size() || QDDD.size() != Q.size())
    throw std::invalid_argument("toolFrameStates: arrays of different lengths");
  const ToolFrameKinematics frame(model);
  std::vector<double> out(12 * Q.size());
  for (std::size_t k = 0; k < Q.size(); ++k) frame.derivatives(Q[k], QD[k], QDD[k], QDDD[k], &out[12 * k]);
  return toFloat64Array(out);
}

// Selected axes (options.axes, default all three) and the symmetric limit
// on each: a number for all of them or one value per axis.
std::vector<Eigen::Index> frameAxes(const em::val& options) {
  std::vector<Eigen::Index> axes;
  if (isSet(options) && isSet(options["axes"]))
    for (double a : toDoubles(options["axes"])) {
      if (a != 0 && a != 1 && a != 2) throw std::invalid_argument("axes must be 0 (x), 1 (y) or 2 (z)");
      axes.push_back(static_cast<Eigen::Index>(a));
    }
  return axes;
}
Vector frameLimit(const em::val& limit, std::size_t count) {
  Vector lim = toVector(limit);
  const auto n = static_cast<Eigen::Index>(count ? count : 3);
  if (lim.size() == 1 && n > 1) lim = Vector::Constant(n, lim[0]);
  if (lim.size() != n) throw std::invalid_argument("limit must have one value per selected axis");
  return lim;
}
ToolFramePtr toolFrameOf(const RobotModelPtr& model, const char* name) {
  if (!model) throw std::invalid_argument(std::string(name) + ": model is null");
  return std::make_shared<const ToolFrameKinematics>(*model);
}

template <typename C, typename K>
void pushToolFrame(ConstraintsJS& limits, K kinematics, const em::val& limit, const em::val& options,
                   const em::val& scale) {
  auto axes = frameAxes(options);
  const Vector lim = frameLimit(limit, axes.size());
  auto fn = piecewiseLinear(scale);
  const constraint::Limits bounds(lim);
  limits.items.push_back(std::make_shared<C>(kinematics, fn ? bounds.scaled(fn) : bounds, std::move(axes)));
}

void toolFrameVelocity(ConstraintsJS& limits, const RobotModelPtr& model, const em::val& limit,
                       const em::val& options, const em::val& scale) {
  const ToolFramePtr f = toolFrameOf(model, "toolFrameVelocity");
  pushToolFrame<constraint::ToolVelocity>(
      limits, [f](const Vector& q, const Vector& qd) { return f->velocity(q, qd); }, limit, options, scale);
}
void toolFrameAcceleration(ConstraintsJS& limits, const RobotModelPtr& model, const em::val& limit,
                           const em::val& options, const em::val& scale) {
  const ToolFramePtr f = toolFrameOf(model, "toolFrameAcceleration");
  pushToolFrame<constraint::ToolAcceleration>(
      limits, [f](const Vector& q, const Vector& qd, const Vector& qdd) { return f->acceleration(q, qd, qdd); },
      limit, options, scale);
}
void toolAngularVelocity(ConstraintsJS& limits, const RobotModelPtr& model, const em::val& limit,
                         const em::val& options, const em::val& scale) {
  if (!model) throw std::invalid_argument("toolAngularVelocity: model is null");
  pushToolFrame<constraint::ToolVelocity>(
      limits, [kinematics = *model](const Vector& q, const Vector& qd) -> Vector {
        return kinematics.toolMotion(q, qd, Vector::Zero(q.size())).w;
      }, limit, options, scale);
}
void toolAngularAcceleration(ConstraintsJS& limits, const RobotModelPtr& model, const em::val& limit,
                             const em::val& options, const em::val& scale) {
  if (!model) throw std::invalid_argument("toolAngularAcceleration: model is null");
  pushToolFrame<constraint::ToolAcceleration>(
      limits, [kinematics = *model](const Vector& q, const Vector& qd, const Vector& qdd) -> Vector {
        return kinematics.toolMotion(q, qd, qdd).wd;
      }, limit, options, scale);
}
void toolFrameJerk(ConstraintsJS& limits, const RobotModelPtr& model, const em::val& limit,
                   const em::val& options, const em::val& scale) {
  const ToolFramePtr f = toolFrameOf(model, "toolFrameJerk");
  pushToolFrame<constraint::ToolJerk>(
      limits,
      [f](const Vector& q, const Vector& qd, const Vector& qdd, const Vector& qddd) {
        return f->jerk(q, qd, qdd, qddd);
      },
      limit, options, scale);
}

// ---------------------------------------------------------------------------
// Image-space velocity: a pinhole camera on the model's tool frame (z along
// the optical axis, x right, y down) and a bound on the pixel speed of
// world points (image_velocity.hpp).

using vegam_ext::PinholeCamera;
using CameraPtr = std::shared_ptr<const PinholeCamera>;

CameraPtr makeCamera(const RobotModelPtr& model, const em::val& options) {
  if (!model) throw std::invalid_argument("Camera: model is null");
  if (!isSet(options)) throw std::invalid_argument("Camera: options { fx, fy, cx, cy } are required");
  const auto num = [&](const char* k, double fallback) {
    return isSet(options[k]) ? options[k].as<double>() : fallback;
  };
  const double fx = num("fx", 0);
  return std::make_shared<const PinholeCamera>(*model, fx, num("fy", fx), num("cx", 0), num("cy", 0));
}

CameraPtr newCamera(const RobotModelPtr& model, const em::val& options) {
  try {
    return makeCamera(model, options);
  } catch (const std::exception& e) {
    throwJsError(e.what());
  }
}

// World points from [[x, y, z], ...] or a flat array.
std::vector<Vec3> toPoints(const em::val& v) {
  if (!isSet(v)) throw std::invalid_argument("points are required");
  const std::vector<double> flat = toDoubles(v.call<em::val>("flat"));
  if (flat.empty() || flat.size() % 3) throw std::invalid_argument("points are [x, y, z] triples");
  std::vector<Vec3> out;
  for (std::size_t i = 0; i < flat.size(); i += 3) out.emplace_back(flat[i], flat[i + 1], flat[i + 2]);
  return out;
}

// Per sample, per point: u, v, du/dt, dv/dt, depth (5 values).
em::val cameraProject(const PinholeCamera& cam, const em::val& q, const em::val& qd, const em::val& points) {
  const int n = cam.model().dof();
  const Vectors Q = toRows(q, n), QD = toRows(qd, n);
  if (QD.size() != Q.size()) throw std::invalid_argument("project: arrays of different lengths");
  const std::vector<Vec3> P = toPoints(points);
  std::vector<double> out(Q.size() * P.size() * 5);
  for (std::size_t k = 0; k < Q.size(); ++k) cam.project(Q[k], QD[k], P, &out[k * P.size() * 5]);
  return toFloat64Array(out);
}

em::val cameraIntrinsics(const PinholeCamera& cam) {
  em::val out = em::val::object();
  out.set("fx", cam.fx());
  out.set("fy", cam.fy());
  out.set("cx", cam.cx());
  out.set("cy", cam.cy());
  return out;
}

void imageVelocity(ConstraintsJS& limits, const CameraPtr& camera, const em::val& points, double limit,
                   const em::val& scale) {
  if (!camera) throw std::invalid_argument("imageVelocity: camera is null");
  limits.items.push_back(
      std::make_shared<vegam_ext::ImageVelocity>(camera, toPoints(points), limit, piecewiseLinear(scale)));
}

// Contact force per unit mass at the tool origin, expressed in tool axes.
em::val toolSpecificForce(const RobotModel& model, const em::val& q, const em::val& qd, const em::val& qdd) {
  const int n = model.dof();
  const Vectors Q = toRows(q, n), QD = toRows(qd, n), QDD = toRows(qdd, n);
  if (QD.size() != Q.size() || QDD.size() != Q.size())
    throw std::invalid_argument("toolSpecificForce: arrays of different lengths");
  std::vector<double> out;
  out.reserve(3 * Q.size());
  for (std::size_t k = 0; k < Q.size(); ++k) {
    const auto force = model.toolMotion(Q[k], QD[k], QDD[k]).a;
    out.insert(out.end(), force.data(), force.data() + 3);
  }
  return toFloat64Array(out);
}

void trayFriction(ConstraintsJS& limits, const RobotModelPtr& model, double mu, const em::val& scale) {
  if (!model) throw std::invalid_argument("trayFriction: model is null");
  limits.items.push_back(std::make_shared<vegam_ext::TrayFriction>(*model, mu, piecewiseLinear(scale)));
}

using vegam_ext::CutterCompliance;
using CutterPtr = CutterCompliance::Ptr;

CutterPtr newCutterCompliance(const RobotModelPtr& model, const em::val& stiffness, double coefficient) {
  if (!model) throw std::invalid_argument("CutterCompliance: model is null");
  return std::make_shared<const CutterCompliance>(*model, perJoint(stiffness, model->dof(), "stiffness"), coefficient);
}

// Per sample: column-major compliance, world displacement, and cutter load in joint space.
em::val cutterStates(const CutterCompliance& cutter, const em::val& q, const em::val& qd, const em::val& engagement) {
  const int n = cutter.model().dof();
  const Vectors Q = toRows(q, n), QD = toRows(qd, n);
  const Vector E = perJoint(engagement, static_cast<int>(Q.size()), "engagement");
  if (QD.size() != Q.size()) throw std::invalid_argument("CutterCompliance: joint arrays of different lengths");
  std::vector<double> matrices, displacement, processTorque;
  matrices.reserve(9 * Q.size());
  displacement.reserve(3 * Q.size());
  processTorque.reserve(static_cast<std::size_t>(n) * Q.size());
  for (std::size_t i = 0; i < Q.size(); ++i) {
    const auto J = cutter.model().toolJacobian(Q[i]);
    const Mat3 C = cutter.compliance(J);
    const Vec3 force = cutter.resistingForce(J * QD[i], E.size() ? E[i] : 1);
    const Vec3 delta = C * force;
    const Vector tau = -J.transpose() * force;
    matrices.insert(matrices.end(), C.data(), C.data() + 9);
    displacement.insert(displacement.end(), delta.data(), delta.data() + 3);
    processTorque.insert(processTorque.end(), tau.data(), tau.data() + n);
  }
  em::val out = em::val::object();
  out.set("compliance", toFloat64Array(matrices));
  out.set("displacement", toFloat64Array(displacement));
  out.set("processTorque", toFloat64Array(processTorque));
  return out;
}

void toolDeflection(ConstraintsJS& limits, const CutterPtr& cutter, double tolerance, const em::val& engagement) {
  limits.items.push_back(std::make_shared<vegam_ext::ToolDeflection>(cutter, tolerance, piecewiseLinear(engagement)));
}

void cuttingTorque(ConstraintsJS& limits, const CutterPtr& cutter, const em::val& limit, const em::val& engagement) {
  if (!cutter) throw std::invalid_argument("cuttingTorque: cutter is null");
  Vector lower, upper;
  torqueBounds(limit, cutter->model().dof(), lower, upper);
  limits.items.push_back(std::make_shared<vegam_ext::CuttingTorque>(cutter, lower, upper, piecewiseLinear(engagement)));
}

void processTorque(ConstraintsJS& limits, const RobotModelPtr& model, const em::val& limit,
                   const em::val& force, const em::val& moment, const em::val& engagement) {
  if (!model) throw std::invalid_argument("processTorque: model is null");
  Vector lower, upper;
  torqueBounds(limit, model->dof(), lower, upper);
  limits.items.push_back(std::make_shared<vegam_ext::ProcessTorque>(
      *model, toVec3(force, "force"), toVec3(moment, "moment"), lower, upper,
      piecewiseLinear(engagement)));
}

// ---------------------------------------------------------------------------
// Path smoothing on given samples. vegam's path.smooth(tolerance) picks its
// own uniform samples; the shim routes path.smooth(tolerance, samples) here.

PathJS smoothPathOn(const PathJS& path, const em::val& tolerance, const em::val& samples) {
  Vector d = toVector(tolerance);
  if (d.size() == 1 && path.dof() > 1) d = Vector::Constant(path.dof(), d[0]);
  return PathJS(smoothPath(path.path, d, toVector(samples)));
}

}  // namespace

EMSCRIPTEN_BINDINGS(vegam_ext) {
  // Methods with optional arguments get their JavaScript signature in
  // shim.js (underscored names here).
  em::class_<RobotModel>("RobotModel")
      .smart_ptr_constructor("RobotModel", &std::make_shared<RobotModel>)
      .function("_addJoint", &G<&addJoint>::call)
      .function("_setPayload", &G<&setPayload>::call)
      .function("payload", &G<&payload>::call)
      .function("setGravity", &G<&setGravity>::call)
      .function("gravity", &G<&gravity>::call)
      .function("dof", &G<&modelDof>::call)
      .function("inverseDynamics", &G<&inverseDynamics>::call)
      .function("massMatrix", &G<&massMatrix>::call)
      .function("toolPose", &G<&toolPose>::call)
      .function("_wrenchTorque", &G<&wrenchTorque>::call)
      .function("toolFrameStates", &G<&toolFrameStates>::call)
      .function("toolSpecificForce", &G<&toolSpecificForce>::call);

  em::function("ext_jointTorque", &G<&jointTorque>::call);
  em::function("ext_jointTorqueRate", &G<&jointTorqueRate>::call);

  em::class_<SuctionGripModel>("SuctionGrip")
      .smart_ptr<SuctionGripPtr>("SuctionGripPtr")
      .constructor(&newSuctionGrip)
      .function("cups", &G<&gripCups>::call)
      .function("ratios", &G<&gripRatios>::call)
      .function("wrench", &G<&gripWrench>::call);
  em::function("ext_suctionGrip", &G<&suctionGrip>::call);

  em::function("ext_toolFrameVelocity", &G<&toolFrameVelocity>::call);
  em::function("ext_toolFrameAcceleration", &G<&toolFrameAcceleration>::call);
  em::function("ext_toolAngularVelocity", &G<&toolAngularVelocity>::call);
  em::function("ext_toolAngularAcceleration", &G<&toolAngularAcceleration>::call);
  em::function("ext_toolFrameJerk", &G<&toolFrameJerk>::call);

  em::class_<PinholeCamera>("Camera")
      .smart_ptr<CameraPtr>("CameraPtr")
      .constructor(&newCamera)
      .function("project", &G<&cameraProject>::call)
      .function("intrinsics", &G<&cameraIntrinsics>::call);
  em::function("ext_imageVelocity", &G<&imageVelocity>::call);
  em::function("ext_trayFriction", &G<&trayFriction>::call);

  em::class_<CutterCompliance>("CutterCompliance")
      .smart_ptr<CutterPtr>("CutterCompliancePtr")
      .constructor(&newCutterCompliance)
      .function("_states", &G<&cutterStates>::call);
  em::function("ext_toolDeflection", &G<&toolDeflection>::call);
  em::function("ext_cuttingTorque", &G<&cuttingTorque>::call);
  em::function("ext_processTorque", &G<&processTorque>::call);
  em::function("ext_smoothPath", &G<&smoothPathOn>::call);
}
