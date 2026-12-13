// The vegam WebAssembly module of the demos: vegam's own bindings plus the
// extensions in this directory (RNEA dynamics and joint torque limits).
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

// jointTorque(model, limit, { fs, fv, torqueSpeedSlope }, scale).
void jointTorque(ConstraintsJS& limits, const RobotModelPtr& model, const em::val& limit,
                 const em::val& options, const em::val& scale) {
  if (!model) throw std::invalid_argument("jointTorque: model is null");
  const int n = model->dof();
  Vector lower, upper;
  torqueBounds(limit, n, lower, upper);
  constraint::JointTorqueOptions opt;
  if (isSet(options)) {
    opt.friction_coeffs = perJoint(options["fs"], n, "fs");
    opt.viscous_coeffs = perJoint(options["fv"], n, "fv");
    opt.torque_speed_slope = perJoint(options["torqueSpeedSlope"], n, "torqueSpeedSlope");
  }
  auto fn = piecewiseLinear(scale);
  limits.items.push_back(
      fn ? std::make_shared<constraint::JointTorque>(rnea(*model), lower, upper, fn, opt)
         : std::make_shared<constraint::JointTorque>(rnea(*model), lower, upper, opt));
}

// jointTorqueRate(model, limit, { fv }, scale): d(tau)/dt of the same RNEA,
// differentiated by vegam with finite differences. Third order (TOPPRA3).
void jointTorqueRate(ConstraintsJS& limits, const RobotModelPtr& model, const em::val& limit,
                     const em::val& options, const em::val& scale) {
  if (!model) throw std::invalid_argument("jointTorqueRate: model is null");
  const int n = model->dof();
  Vector lower, upper;
  torqueBounds(limit, n, lower, upper);
  constraint::JointTorqueRateOptions opt;
  if (isSet(options)) opt.viscous_coeffs = perJoint(options["fv"], n, "fv");
  const constraint::JointTorqueRate::InverseDynamics id = rnea(*model);
  auto fn = piecewiseLinear(scale);
  limits.items.push_back(
      fn ? std::make_shared<constraint::JointTorqueRate>(id, lower, upper, fn, opt)
         : std::make_shared<constraint::JointTorqueRate>(id, lower, upper, opt));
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
      .function("toolPose", &G<&toolPose>::call);

  em::function("ext_jointTorque", &G<&jointTorque>::call);
  em::function("ext_jointTorqueRate", &G<&jointTorqueRate>::call);
}
