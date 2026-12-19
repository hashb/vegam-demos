// Helpers shared by the C++ examples: reading a demo's data file, building a
// robot model from its chain, the tool point's motion in world axes, limit
// scales along the path, and sampling a trajectory.
//
// The robot model, dynamics and the demo-specific constraints come from
// ../../ext (header-only, plain C++ on vegam's public API). Everything vegam
// itself provides (paths, constraints, plan) is used directly in the examples.
#ifndef VEGAM_DEMOS_EXAMPLES_COMMON_HPP
#define VEGAM_DEMOS_EXAMPLES_COMMON_HPP

#include <nlohmann/json.hpp>
#include <vegam/all.hpp>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "robot_model.hpp"
#include "tool_frame.hpp"

namespace examples {

using json = nlohmann::json;
using vegam::Vector;
using vegam::Vectors;
using vegam_ext::Mat3;
using vegam_ext::RobotModel;
using vegam_ext::Vec3;
using Constraints = vegam::LinearConstraintPtrs;

// ---------------------------------------------------------------------------
// Data files (../data/<name>.json, written by ../export_paths.mjs).

inline json loadData(const std::string& name) {
  const std::string file = std::string(VEGAM_EXAMPLES_DATA) + "/" + name + ".json";
  std::ifstream in(file);
  if (!in) throw std::runtime_error("cannot open " + file);
  return json::parse(in);
}

inline Vector toVector(const json& values) {
  Vector v(static_cast<Eigen::Index>(values.size()));
  for (Eigen::Index i = 0; i < v.size(); ++i) v[i] = values[static_cast<std::size_t>(i)].get<double>();
  return v;
}

inline Vectors toVectors(const json& rows) {
  Vectors out;
  for (const json& row : rows) out.push_back(toVector(row));
  return out;
}

inline Vec3 toVec3(const json& values) { return Vec3(values[0], values[1], values[2]); }

// A RobotModel from a chain in the format of the demos' RobotModel.fromChain:
// one entry per URDF joint with its origin (xyz, rpy), its axis (none for a
// fixed joint) and optionally the <inertial> of its child link.
inline RobotModel robotFromChain(const json& chain) {
  RobotModel model;
  for (const json& j : chain) {
    const std::string type = j.value("type", j.contains("axis") ? "revolute" : "fixed");
    const auto origin = vegam_ext::Transform::fromXyzRpy(j.contains("xyz") ? toVec3(j["xyz"]) : Vec3::Zero(),
                                                         j.contains("rpy") ? toVec3(j["rpy"]) : Vec3::Zero());
    vegam_ext::Inertia inertial;
    if (j.contains("inertial")) {
      const json& in = j["inertial"];
      const std::vector<double> I = in.value("inertia", std::vector<double>(6, 0.0));
      Mat3 tensor = Mat3::Zero();
      if (I.size() == 3) tensor = Vec3(I[0], I[1], I[2]).asDiagonal();
      else tensor = vegam_ext::inertiaTensor(I.data());
      inertial = vegam_ext::Inertia::fromCom(
          in.value("mass", 0.0), in.contains("xyz") ? toVec3(in["xyz"]) : Vec3::Zero(),
          vegam_ext::rpyToMatrix(in.contains("rpy") ? toVec3(in["rpy"]) : Vec3::Zero()), tensor);
    }
    using Type = RobotModel::JointType;
    const Type t = type == "fixed" ? Type::Fixed : type == "prismatic" ? Type::Prismatic : Type::Revolute;
    model.addJoint(t, origin, t == Type::Fixed ? Vec3::UnitZ() : toVec3(j["axis"]),
                   j.contains("inertial") ? &inertial : nullptr);
  }
  return model;
}

// ---------------------------------------------------------------------------
// Motion of the tool point (the origin of the model's tool frame): position,
// velocity, acceleration and jerk, exact from a Taylor expansion through the
// chain. In world axes by default, or in the tool frame's own axes.

struct ToolState {
  Vec3 p, v, a, j;
};

class ToolPoint {
 public:
  explicit ToolPoint(const RobotModel& model) : m_kinematics(std::make_shared<vegam_ext::ToolFrameKinematics>(model)) {}

  ToolState world(const Vector& q, const Vector& qd, const Vector& qdd, const Vector& qddd) const {
    vegam_ext::detail::JetMat3 R;
    vegam_ext::detail::JetVec3 p;
    m_kinematics->poseJets(q, qd, qdd, qddd, R, p);
    ToolState s;
    for (int r = 0; r < 3; ++r) {
      s.p[r] = p[r].c[0];
      s.v[r] = p[r].c[1];
      s.a[r] = 2 * p[r].c[2];
      s.j[r] = 6 * p[r].c[3];
    }
    return s;
  }

  ToolState toolAxes(const Vector& q, const Vector& qd, const Vector& qdd, const Vector& qddd) const {
    double out[12];
    m_kinematics->derivatives(q, qd, qdd, qddd, out);
    ToolState s;
    s.p = Vec3(out[0], out[1], out[2]);
    s.v = Vec3(out[3], out[4], out[5]);
    s.a = Vec3(out[6], out[7], out[8]);
    s.j = Vec3(out[9], out[10], out[11]);
    return s;
  }

  // Callbacks for vegam's ToolVelocityNorm, ToolAccelerationNorm and ToolJerkNorm (world axes).
  std::function<Vector(const Vector&, const Vector&)> velocity() const {
    return [self = *this](const Vector& q, const Vector& qd) -> Vector {
      const Vector z = Vector::Zero(q.size());
      return self.world(q, qd, z, z).v;
    };
  }
  std::function<Vector(const Vector&, const Vector&, const Vector&)> acceleration() const {
    return [self = *this](const Vector& q, const Vector& qd, const Vector& qdd) -> Vector {
      return self.world(q, qd, qdd, Vector::Zero(q.size())).a;
    };
  }
  std::function<Vector(const Vector&, const Vector&, const Vector&, const Vector&)> jerk() const {
    return [self = *this](const Vector& q, const Vector& qd, const Vector& qdd, const Vector& qddd) -> Vector {
      return self.world(q, qd, qdd, qddd).j;
    };
  }

  // The same in the tool frame's axes, for ToolVelocity and ToolJerk with `axes`.
  std::function<Vector(const Vector&, const Vector&)> frameVelocity() const {
    return [k = m_kinematics](const Vector& q, const Vector& qd) -> Vector { return k->velocity(q, qd); };
  }
  std::function<Vector(const Vector&, const Vector&, const Vector&, const Vector&)> frameJerk() const {
    return [k = m_kinematics](const Vector& q, const Vector& qd, const Vector& qdd, const Vector& qddd) -> Vector {
      return k->jerk(q, qd, qdd, qddd);
    };
  }

 private:
  std::shared_ptr<const vegam_ext::ToolFrameKinematics> m_kinematics;
};

// ---------------------------------------------------------------------------
// Limits that change along the path. vegam's constraints take a `scale(s)`
// that multiplies the limit at path position s.

// Linear between the knots (s[i], v[i]), constant outside. A repeated knot
// position makes a step, as `scale = { s, v }` in the browser demos.
inline vegam::constraint::ScalarLimitFn piecewiseLinear(std::vector<double> s, std::vector<double> v) {
  if (s.size() != v.size() || s.empty()) throw std::invalid_argument("piecewiseLinear: bad knots");
  return [s = std::move(s), v = std::move(v)](double x) {
    if (x <= s.front()) return v.front();
    if (x >= s.back()) return v.back();
    const std::size_t i = static_cast<std::size_t>(std::upper_bound(s.begin(), s.end(), x) - s.begin());
    if (s[i] <= s[i - 1]) return v[i];
    const double w = (x - s[i - 1]) / (s[i] - s[i - 1]);
    return (1 - w) * v[i - 1] + w * v[i];
  };
}

// A factor of `value` on [s0, s1] (the lowest one where zones overlap) and
// `off` everywhere else. A large `off` switches a limit off outside its zones.
struct Zone {
  double s0, s1, value;
};

inline vegam::constraint::ScalarLimitFn zoneScale(const std::vector<Zone>& zones, double start, double end,
                                                  double off) {
  std::vector<double> cuts{start, end};
  for (const Zone& z : zones)
    for (double c : {z.s0, z.s1})
      if (c >= start && c <= end) cuts.push_back(c);
  std::sort(cuts.begin(), cuts.end());
  cuts.erase(std::unique(cuts.begin(), cuts.end()), cuts.end());
  std::vector<double> s, v;
  for (std::size_t i = 0; i + 1 < cuts.size(); ++i) {
    const double mid = 0.5 * (cuts[i] + cuts[i + 1]);
    double value = off;
    for (const Zone& z : zones)
      if (mid >= z.s0 && mid <= z.s1) value = std::min(value, z.value);
    if (!v.empty() && v.back() == value) {
      s.back() = cuts[i + 1];
      continue;
    }
    s.insert(s.end(), {cuts[i], cuts[i + 1]});
    v.insert(v.end(), {value, value});
  }
  return piecewiseLinear(s, v);
}

// ---------------------------------------------------------------------------
// Planning and sampling.

inline vegam::PlanResult planOrThrow(const vegam::GeometricPathPtr& path, const Constraints& constraints,
                                     const vegam::PlanOptions& options = {}) {
  vegam::PlanResult result = vegam::plan(path, constraints, options);
  if (!result.ok()) throw std::runtime_error("planning failed: " + result.data.message);
  return result;
}

// Samples of a trajectory every `dt` seconds (and at its end): time, path
// position and joint position, velocity, acceleration and jerk.
struct Samples {
  Vector t, s;
  Vectors q, qd, qdd, qddd;
  std::size_t size() const { return static_cast<std::size_t>(t.size()); }
};

inline Samples sample(const vegam::Parameterizer& trajectory, double dt) {
  Samples out;
  trajectory.sampleAtCycle(dt, out.t, out.q, out.qd, out.qdd, out.qddd);
  Vector sd, sdd, sddd;
  trajectory.evalPathPosition(out.t, out.s, sd, sdd, sddd);
  return out;
}

// Largest |x[i][j]| / limit[j] over the samples.
inline double peakRatio(const Vectors& x, const Vector& limit) {
  double peak = 0;
  for (const Vector& row : x) peak = std::max(peak, row.cwiseAbs().cwiseQuotient(limit).maxCoeff());
  return peak;
}

}  // namespace examples

#endif
