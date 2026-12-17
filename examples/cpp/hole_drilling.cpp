// Hole drilling: a UR5 with a drill spindle drills 24 holes in a curved
// panel. Each hole: hover, approach, plunge 36 mm/s along the drill axis
// against 185 N of thrust, retract. The thrust and the spindle's reaction
// moment load the joints on top of the robot's own dynamics.
//
// Three ways to time the same holes:
//
// - blended: one blended path through every hole. Along the drill axis the
//   speed limit is the plunge feed during the plunge, the retract speed on
//   the way out and the air speed elsewhere; sideways it stays under 8 mm/s
//   while the bit is in the panel (ToolVelocity with callbacks in the drill
//   frame, one for z and one for x and y, each with a scale along the
//   path). ProcessTorque (../../ext/process_wrench.hpp) limits the joint
//   torques with the drilling wrench added while the bit cuts.
// - rest to rest: a stop-and-go program, one plan per move (approach,
//   plunge, retract, travel), with the same kind of limits.
// - no wrench: the blended path with fast joint limits only, unaware of
//   the drilling: it plunges far too fast and overloads the joints.
#include "common.hpp"
#include "process_wrench.hpp"

using namespace examples;
using namespace vegam::constraint;

const Vector velocity = (Vector(6) << 3.15, 3.15, 3.15, 3.2, 3.2, 3.2).finished();
const Vector torque = (Vector(6) << 150, 150, 150, 28, 28, 28).finished();  // N m, rated
const Vec3 thrust(0, 0, 185);   // N, drill frame (z into the panel)
const Vec3 reaction(0, 0, 2.2);  // N m, spindle reaction about the drill axis
const double plungeFeed = 0.036;  // m/s
const double lateralSpeed = 0.008;  // m/s, sideways while drilling
const double airSpeed = 0.85, retractSpeed = 0.18;  // m/s
const double drillAcceleration = 6;  // m/s^2
const double tick = 0.004;           // s, controller period

// Knots of a piecewise-linear scale, kept increasing: a knot at or before
// the last one replaces its value.
struct Schedule {
  std::vector<double> s, v;
  void push(double sk, double vk) {
    if (!s.empty() && sk < s.back()) sk = s.back();
    if (!s.empty() && std::abs(sk - s.back()) < 1e-7) {
      v.back() = vk;
      return;
    }
    s.push_back(sk);
    v.push_back(vk);
  }
  ScalarLimitFn fn() const { return piecewiseLinear(s, v); }
};

struct Result {
  double duration = 0, torque = 0, feed = 0;  // peak torque ratio, fastest plunge [m/s]
};

// Peak torque (dynamics plus the drilling wrench while engaged) and the
// fastest feed along the drill axis while the bit is in the panel.
void measure(const vegam::Parameterizer& trajectory, const RobotModel& drill, const ScalarLimitFn& engagement,
             Result& out) {
  const ToolPoint tip(drill);
  const Samples smp = sample(trajectory, 2 * tick);
  for (std::size_t i = 0; i < smp.size(); ++i) {
    const double e = engagement ? engagement(smp.s[Eigen::Index(i)]) : 0;
    const Vector tau =
        drill.inverseDynamics(smp.q[i], smp.qd[i], smp.qdd[i]) + e * drill.wrenchTorque(smp.q[i], thrust, reaction);
    out.torque = std::max(out.torque, tau.cwiseAbs().cwiseQuotient(torque).maxCoeff());
    if (e > 0.5) out.feed = std::max(out.feed, tip.frameVelocity()(smp.q[i], smp.qd[i])[2]);
  }
  out.duration += trajectory.duration();
}

int main() {
  const json data = loadData("hole_drilling");
  const RobotModel drill = robotFromChain(data["robot"]);  // base to the drill tip, z into the panel
  const ToolPoint tip(drill);
  const Vectors waypoints = toVectors(data["waypoints"]);
  const json& holes = data["holes"];  // waypoint indices: hover, entry, bottom, retract
  vegam::PlanOptions options;
  options.algorithm = vegam::PlanOptions::Algorithm::TOPPRA;
  options.cycle_time = tick;
  // The drilling limits: feed along the drill axis (z), sideways speed (x, y)
  // and joint torques with the drilling wrench, each with an optional scale.
  const auto frameSpeed = [&](double limit, ToolVelocity::Axes axes, const ScalarLimitFn& scale) {
    const Vector lim = Vector::Constant(Eigen::Index(axes.size()), limit);
    return scale ? std::make_shared<ToolVelocity>(tip.frameVelocity(), lim, scale, axes)
                 : std::make_shared<ToolVelocity>(tip.frameVelocity(), lim, axes);
  };
  const auto plunge = [&](ScalarLimitFn zScale, ScalarLimitFn lateralScale, ScalarLimitFn engagement) {
    return Constraints{
        frameSpeed(plungeFeed, {2}, zScale), frameSpeed(lateralSpeed, {0, 1}, lateralScale),
        std::make_shared<vegam_ext::ProcessTorque>(drill, thrust, reaction, -torque, torque, engagement)};
  };

  // Blended: the scales along the path, from the waypoints of each hole.
  const auto path = vegam::PiecewisePolyPath::blendedWaypoints(waypoints, 0.036);
  const Vector knots = path->waypointPositions();
  const double start = path->pathInterval()[0], end = path->pathInterval()[1];
  const double air = airSpeed / plungeFeed, retract = retractSpeed / plungeFeed, lateralAir = airSpeed / lateralSpeed;
  Schedule z, lateral, engagement;  // drill axis speed, sideways speed, drilling wrench (0 to 1)
  z.push(start, air), lateral.push(start, lateralAir), engagement.push(start, 0);
  for (const json& h : holes) {
    const double hover = knots[h[0].get<int>()], entry = knots[h[1].get<int>()];
    const double bottom = knots[h[2].get<int>()], out = knots[h[3].get<int>()];
    z.push(hover + 0.45 * (entry - hover), air), z.push(entry, 1), z.push(bottom, 1);
    z.push(bottom + 0.12 * (out - bottom), retract), z.push(out, air);
    lateral.push(hover + 0.55 * (entry - hover), lateralAir), lateral.push(entry, 1);
    lateral.push(bottom + 0.15 * (out - bottom), 1), lateral.push(out, lateralAir);
    engagement.push(entry, 0), engagement.push(entry + 0.12 * (bottom - entry), 1), engagement.push(bottom, 1);
    engagement.push(bottom + 0.10 * (out - bottom), 0);
  }
  z.push(end, air), lateral.push(end, lateralAir), engagement.push(end, 0);

  Result blended;
  Constraints limits = plunge(z.fn(), lateral.fn(), engagement.fn());
  limits.push_back(std::make_shared<JointVelocity>(velocity));
  limits.push_back(std::make_shared<JointAcceleration>((Vector(6) << 12, 12, 16, 22, 22, 22).finished()));
  limits.push_back(std::make_shared<ToolAccelerationNorm>(tip.acceleration(), drillAcceleration));
  measure(*planOrThrow(path, limits, options).trajectory, drill, engagement.fn(), blended);

  // Rest to rest: travel to the hover pose, approach, plunge, retract.
  Result stops;
  for (std::size_t k = 0; k < holes.size(); ++k) {
    const json& h = holes[k];
    std::vector<std::pair<std::string, Vectors>> moves;
    if (k > 0) moves.push_back({"air", {waypoints[holes[k - 1][3].get<int>()], waypoints[h[0].get<int>()]}});
    moves.push_back({"air", {waypoints[h[0].get<int>()], waypoints[h[1].get<int>()]}});
    moves.push_back({"plunge", Vectors(waypoints.begin() + h[1].get<int>(), waypoints.begin() + h[2].get<int>() + 1)});
    moves.push_back({"retract", {waypoints[h[2].get<int>()], waypoints[h[3].get<int>()]}});
    for (const auto& [kind, points] : moves) {
      const auto part = vegam::PiecewisePolyPath::blendedWaypoints(points, 0.015);
      const double s0 = part->pathInterval()[0], s1 = part->pathInterval()[1];
      ScalarLimitFn cutting;
      Constraints moveLimits;
      if (kind == "plunge") {
        cutting = piecewiseLinear({s0, s0 + 0.12 * (s1 - s0), s1}, {0, 1, 1});
        moveLimits = plunge(nullptr, nullptr, cutting);
      } else {
        const double speed = kind == "retract" ? retractSpeed : airSpeed;
        moveLimits = {frameSpeed(speed, {0, 1, 2}, nullptr),
                      std::make_shared<JointTorque>(
                          [drill](const Vector& q, const Vector& qd, const Vector& qdd) {
                            return drill.inverseDynamics(q, qd, qdd);
                          },
                          torque)};
      }
      moveLimits.push_back(std::make_shared<JointVelocity>(velocity));
      moveLimits.push_back(std::make_shared<JointAcceleration>((Vector(6) << 10, 10, 12, 18, 18, 18).finished()));
      moveLimits.push_back(std::make_shared<ToolAccelerationNorm>(tip.acceleration(), drillAcceleration));
      measure(*planOrThrow(part, moveLimits, options).trajectory, drill, cutting, stops);
    }
  }

  // No wrench: fast joint limits only.
  Result fast;
  const Constraints jointsOnly{
      std::make_shared<JointVelocity>(velocity),
      std::make_shared<JointAcceleration>((Vector(6) << 22, 22, 28, 40, 40, 40).finished())};
  measure(*planOrThrow(path, jointsOnly, options).trajectory, drill, engagement.fn(), fast);

  const double n = static_cast<double>(holes.size());
  std::printf("%-13s %9s %14s %12s %21s\n", "", "time [s]", "per hole [s]", "peak torque", "fastest plunge [mm/s]");
  for (const auto& [name, r] : {std::pair<const char*, Result>{"blended", blended}, {"rest to rest", stops},
                                {"no wrench", fast}})
    std::printf("%-13s %9.3f %14.3f %12.2f %21.1f\n", name, r.duration, r.duration / n, r.torque, 1000 * r.feed);
  return 0;
}
