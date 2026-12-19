// Random bin picking: one pick-and-place cycle of a UR5 with a suction cup,
// planned as a single blended path whose limits change along it.
//
//   depart (straight up, carrying) -> transfer (carrying) -> release on the
//   fly over the target tote -> return (empty) -> approach (straight down)
//
// The robot only stops at the next grasp. Each limit that applies to part of
// the path is a vegam constraint with a scale(s) that switches it off
// elsewhere (a large factor):
//
// - carrying: joint jerk at half the limit, TCP speed, acceleration and jerk;
// - straight moves at the totes: TCP speed;
// - around the release: a lower TCP speed so the item drops where planned.
//
// The same path is timed with TOPPRA3 (jerk limited) and TOPPRA (second
// order: no jerk limits).
#include "common.hpp"

using namespace examples;
using namespace vegam::constraint;

int main() {
  const json data = loadData("bin_picking");
  const RobotModel robot = robotFromChain(data["robot"]);  // base to the suction cup
  const ToolPoint tcp(robot);
  const Vectors waypoints = toVectors(data["waypoints"]);
  const json& segments = data["segments"];  // segment i: waypoint i to i + 1
  const std::size_t release = data["release"];

  const auto path = vegam::PiecewisePolyPath::blendedWaypoints(waypoints, Vector::Constant(1, 0.15));
  const Vector sw = path->waypointPositions();  // path position of each waypoint
  const double start = sw[0], end = sw[sw.size() - 1];
  const double OFF = 100;  // the factor that switches a limit off

  // Zones along the path from the segment labels.
  std::vector<Zone> carry, speed, carryJerk;
  for (std::size_t i = 0; i < segments.size(); ++i) {
    const auto k = static_cast<Eigen::Index>(i);
    if (segments[i]["carry"]) {
      carry.push_back({sw[k], sw[k + 1], 1});
      speed.push_back({sw[k], sw[k + 1], 1.0});  // m/s while carrying
      carryJerk.push_back({sw[k], sw[k + 1], 0.5});
    }
    if (segments[i]["linear"]) speed.push_back({sw[k], sw[k + 1], 0.4});  // m/s on straight moves
  }
  const auto r = static_cast<Eigen::Index>(release);
  const double before = std::min(0.12, 0.5 * (sw[r] - sw[r - 1])), after = std::min(0.12, 0.5 * (sw[r + 1] - sw[r]));
  speed.push_back({sw[r] - before, sw[r] + after, 0.3});  // m/s around the release

  const Vector velocity = (Vector(6) << 3.15, 3.15, 3.15, 3.2, 3.2, 3.2).finished();
  const Vector acceleration = (Vector(6) << 8, 8, 10, 15, 15, 15).finished();
  const Vector jerk = (Vector(6) << 80, 80, 100, 150, 150, 150).finished();

  std::printf("%-9s %9s %12s %20s %20s\n", "solver", "time [s]", "release [s]", "carry acc [m/s2]",
              "carry jerk [m/s3]");
  for (const bool jerkLimited : {true, false}) {
    // Limits given as 1 and scaled along the path take their value from the zones.
    Constraints limits{std::make_shared<JointVelocity>(velocity),
                       std::make_shared<JointAcceleration>(acceleration),
                       std::make_shared<ToolVelocityNorm>(tcp.velocity(),
                                                          scaledLimit(1.0, zoneScale(speed, start, end, OFF))),
                       std::make_shared<ToolAccelerationNorm>(tcp.acceleration(),
                                                              scaledLimit(4.0, zoneScale(carry, start, end, OFF)))};
    if (jerkLimited) {
      limits.push_back(std::make_shared<JointJerk>(Limits(jerk).scaled(zoneScale(carryJerk, start, end, 1))));
      limits.push_back(
          std::make_shared<ToolJerkNorm>(tcp.jerk(), scaledLimit(40.0, zoneScale(carry, start, end, OFF))));
    }
    vegam::PlanOptions options;
    options.algorithm = jerkLimited ? vegam::PlanOptions::Algorithm::TOPPRA3 : vegam::PlanOptions::Algorithm::TOPPRA;
    const vegam::PlanResult result = planOrThrow(path, limits, options);
    const vegam::Parameterizer& trajectory = *result.trajectory;

    // Peak TCP acceleration and jerk while carrying, on 4 ms samples.
    const Samples s = sample(trajectory, 0.004);
    double peakAcceleration = 0, peakJerk = 0;
    for (std::size_t i = 0; i < s.size(); ++i) {
      if (s.s[static_cast<Eigen::Index>(i)] > sw[r]) break;  // the item is released
      const ToolState state = tcp.world(s.q[i], s.qd[i], s.qdd[i], s.qddd[i]);
      peakAcceleration = std::max(peakAcceleration, state.a.norm());
      peakJerk = std::max(peakJerk, state.j.norm());
    }
    std::printf("%-9s %9.3f %12.3f %20.2f %20.1f\n", jerkLimited ? "TOPPRA3" : "TOPPRA", trajectory.duration(),
                trajectory.timeAtPathPosition(sw[r]), peakAcceleration, peakJerk);
  }
  return 0;
}
