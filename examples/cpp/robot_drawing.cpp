// Robot drawing: a UR5 draws an origami cat with a pen on a tilted board.
// The line looks even when the pen moves at a steady speed on the paper,
// 180 mm/s here.
//
// Three ways to time the same drawing:
//
// - blended: one blended path through every waypoint, strokes and pen
//   lifts. The pen speed limit is 180 mm/s on the strokes and 0.75 m/s in
//   the air (ToolVelocityNorm with a scale along the path), with limits on
//   the pen's acceleration and jerk, so the pen sweeps through corners and
//   between strokes without stopping.
// - rest to rest: a stop-and-go program, one plan per move (lower the pen,
//   draw a stroke, lift, travel) with the same limits.
// - joints only: the blended path with joint limits alone.
#include "common.hpp"

using namespace examples;
using namespace vegam::constraint;

const Vector velocity = (Vector(6) << 3.15, 3.15, 3.15, 3.2, 3.2, 3.2).finished();
const Vector acceleration = (Vector(6) << 10, 10, 12, 18, 18, 18).finished();
const Vector jerk = (Vector(6) << 120, 120, 150, 220, 220, 220).finished();
const double drawSpeed = 0.18;  // m/s, pen on the paper
const double airSpeed = 0.75;   // m/s, pen lifted
const double penAcceleration = 4.5;  // m/s^2
const double penJerk = 55;           // m/s^3
const double blend = 0.04;           // rad, corner tolerance of the blended path
const double tick = 0.008;           // s, controller period

// Joint samples of a plan and whether the pen is down at each.
struct Motion {
  Vectors q, qd, qdd, qddd;
  std::vector<bool> penDown;
  double duration = 0;
};

void printSummary(const char* name, const Motion& m, const ToolPoint& pen) {
  // Over the drawn length: the share at 180 mm/s +- 15 %, and the peak pen jerk.
  double drawn = 0, steady = 0, peakJerk = 0;
  Vec3 previous = Vec3::Zero();
  for (std::size_t i = 0; i < m.q.size(); ++i) {
    const ToolState s = pen.world(m.q[i], m.qd[i], m.qdd[i], m.qddd[i]);
    peakJerk = std::max(peakJerk, s.j.norm());
    if (i > 0 && m.penDown[i - 1]) {
      const double length = (s.p - previous).norm();
      drawn += length;
      if (std::abs(s.v.norm() - drawSpeed) <= 0.15 * drawSpeed) steady += length;
    }
    previous = s.p;
  }
  std::printf("%-13s %9.3f %25.1f%% %16.1f\n", name, m.duration, 100 * steady / drawn, peakJerk);
}

Constraints limitsOf(const ToolPoint& pen, const ScalarLimitFn& speedScale, double speed, bool tool) {
  Constraints limits{std::make_shared<JointVelocity>(velocity), std::make_shared<JointAcceleration>(acceleration),
                     std::make_shared<JointJerk>(jerk)};
  if (!tool) return limits;
  limits.push_back(speedScale ? std::make_shared<ToolVelocityNorm>(pen.velocity(), scaledLimit(speed, speedScale))
                              : std::make_shared<ToolVelocityNorm>(pen.velocity(), speed));
  limits.push_back(std::make_shared<ToolAccelerationNorm>(pen.acceleration(), penAcceleration));
  limits.push_back(std::make_shared<ToolJerkNorm>(pen.jerk(), penJerk));
  return limits;
}

int main() {
  const json data = loadData("robot_drawing");
  const ToolPoint pen(robotFromChain(data["robot"]));  // base to the pen tip
  vegam::PlanOptions options;
  options.cycle_time = tick;

  // Blended: the pen speed limit is 180 mm/s from each pen-down waypoint to
  // the pen-up one, and rises to 0.75 m/s between strokes (the ramps start
  // 55 % of the way from the previous waypoint and end 45 % of the way to
  // the next).
  const auto path =
      vegam::PiecewisePolyPath::blendedWaypoints(toVectors(data["waypoints"]), Vector::Constant(1, blend));
  const Vector knots = path->waypointPositions();
  const double ratio = airSpeed / drawSpeed;
  std::vector<double> s{path->pathInterval()[0]}, v{ratio};
  for (const json& stroke : data["strokes"]) {
    const Eigen::Index down = stroke[0], up = stroke[1];
    s.insert(s.end(), {knots[down - 1] + 0.55 * (knots[down] - knots[down - 1]), knots[down], knots[up],
                       knots[up] + 0.45 * (knots[up + 1] - knots[up])});
    v.insert(v.end(), {ratio, 1, 1, ratio});
  }
  s.push_back(path->pathInterval()[1]);
  v.push_back(ratio);
  const auto speedScale = piecewiseLinear(s, v);

  const auto blendedMotion = [&](bool tool) {
    const vegam::PlanResult result = planOrThrow(path, limitsOf(pen, speedScale, drawSpeed, tool), options);
    const Samples smp = sample(*result.trajectory, tick);
    Motion m{smp.q, smp.qd, smp.qdd, smp.qddd, {}, result.trajectory->duration()};
    for (std::size_t i = 0; i < smp.size(); ++i) {
      const double at = smp.s[Eigen::Index(i)];
      m.penDown.push_back(std::any_of(data["strokes"].begin(), data["strokes"].end(), [&](const json& st) {
        return at >= knots[st[0].get<Eigen::Index>()] && at <= knots[st[1].get<Eigen::Index>()];
      }));
    }
    return m;
  };

  // Rest to rest: one plan per move, end to end.
  Motion stops;
  for (const json& move : data["rest_to_rest"]) {
    const bool down = move["pen_down"];
    const auto part = vegam::PiecewisePolyPath::blendedWaypoints(toVectors(move["waypoints"]),
                                                                 Vector::Constant(1, std::min(blend, 0.025)));
    const vegam::PlanResult result =
        planOrThrow(part, limitsOf(pen, nullptr, down ? drawSpeed : airSpeed, true), options);
    const Samples smp = sample(*result.trajectory, tick);
    for (std::size_t i = stops.q.empty() ? 0 : 1; i < smp.size(); ++i) {  // the first sample repeats the last
      stops.q.push_back(smp.q[i]);
      stops.qd.push_back(smp.qd[i]);
      stops.qdd.push_back(smp.qdd[i]);
      stops.qddd.push_back(smp.qddd[i]);
      stops.penDown.push_back(down);
    }
    stops.duration += result.trajectory->duration();
  }

  std::printf("%-13s %9s %26s %16s\n", "", "time [s]", "drawn at 180 mm/s +- 15%", "pen jerk [m/s3]");
  printSummary("blended", blendedMotion(true), pen);
  printSummary("rest to rest", stops, pen);
  printSummary("joints only", blendedMotion(false), pen);
  return 0;
}
