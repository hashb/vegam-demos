// Spray painting: a UR5 sprays a car door in six horizontal passes, 70 mm
// apart. The paint film is even only if the gun crosses the door at a steady
// speed, 240 mm/s here.
//
// Two ways to time the same raster (a cubic spline through the joint
// samples, at path positions in metres of gun travel):
//
// - controlled: the gun speed along the passes (the nozzle frame's x axis)
//   capped at 240 mm/s with vegam's ToolVelocity and a callback in the
//   nozzle frame, and the gun's jerk limited (ToolJerkNorm). Joint limits
//   still apply. The gun runs at 1 m/s at most off the door.
// - joint: joint limits only, the joint speeds scaled down over the door so
//   that a pass takes as long as at 240 mm/s on average. The gun speed then
//   follows the arm's geometry.
#include "common.hpp"

using namespace examples;
using namespace vegam::constraint;

int main() {
  const json data = loadData("spray_painting");
  const ToolPoint nozzle(robotFromChain(data["robot"]));  // base to the nozzle: z to the door, x along the passes
  const Vectors waypoints = toVectors(data["waypoints"]);
  const Vector positions = toVector(data["positions"]);  // m of gun travel
  std::vector<std::pair<Eigen::Index, Eigen::Index>> passes;  // first and last waypoint across the door
  for (const json& pass : data["passes"]) passes.emplace_back(pass[0], pass[1]);

  const Vector velocity = (Vector(6) << 3.15, 3.15, 3.15, 3.2, 3.2, 3.2).finished();
  const Vector acceleration = (Vector(6) << 8, 8, 10, 15, 15, 15).finished();
  const Vector jerk = (Vector(6) << 80, 80, 100, 150, 150, 150).finished();
  const double speed = 0.24;    // m/s, gun speed across the door
  const double gunJerk = 32;    // m/s^3
  const double doorWidth = 0.6;  // m

  // joint: the factor on the joint speeds for which the passes take as long
  // as at the gun speed, if the slowest joint sets the pace.
  double unitTime = 0;
  for (const auto& [first, last] : passes)
    for (Eigen::Index i = first + 1; i <= last; ++i)
      unitTime += (waypoints[i] - waypoints[i - 1]).cwiseAbs().cwiseQuotient(velocity).maxCoeff();
  const double jointScale = unitTime * speed / (doorWidth * static_cast<double>(passes.size()));

  // A gridpoint at every waypoint and halfway between.
  std::vector<double> grid{positions[0]};
  for (Eigen::Index i = 1; i < positions.size(); ++i)
    grid.insert(grid.end(), {0.5 * (positions[i - 1] + positions[i]), positions[i]});

  const auto path = vegam::PiecewisePolyPath::cubicSpline(waypoints, positions, {"not-a-knot", "not-a-knot"});
  std::printf("%-11s %9s %22s %20s %16s\n", "", "time [s]", "gun speed [mm/s]", "within 5% of speed",
              "gun jerk [m/s3]");
  for (const bool controlled : {true, false}) {
    // The limit at `cap` over the door (ramped in over 2 cm, 5 cm before it) and at 1 elsewhere.
    const double cap = controlled ? speed : jointScale;
    std::vector<double> s, v;
    for (const auto& [first, last] : passes) {
      s.insert(s.end(),
               {positions[first] - 0.07, positions[first] - 0.05, positions[last] + 0.05, positions[last] + 0.07});
      v.insert(v.end(), {1, cap, cap, 1});
    }
    Constraints limits{std::make_shared<JointAcceleration>(acceleration), std::make_shared<JointJerk>(jerk)};
    if (controlled) {
      limits.push_back(std::make_shared<JointVelocity>(velocity));
      limits.push_back(std::make_shared<ToolVelocity>(nozzle.frameVelocity(),
                                                      Limits(Vector::Ones(1)).scaled(piecewiseLinear(s, v)),
                                                      ToolVelocity::Axes{0}));
      limits.push_back(std::make_shared<ToolJerkNorm>(nozzle.jerk(), gunJerk));
    } else {
      limits.push_back(std::make_shared<JointVelocity>(Limits(velocity).scaled(piecewiseLinear(s, v))));
    }
    vegam::PlanOptions options;
    options.algorithm = vegam::PlanOptions::Algorithm::TOPPRA3;
    options.gridpoints = Eigen::Map<const Vector>(grid.data(), static_cast<Eigen::Index>(grid.size()));
    options.cycle_time = 0.004;
    const vegam::PlanResult result = planOrThrow(path, limits, options);

    // Gun speed over the door and jerk everywhere, on 4 ms samples.
    const Samples smp = sample(*result.trajectory, 0.004);
    double low = 1e9, high = 0, peakJerk = 0;
    int over = 0, steady = 0;
    for (std::size_t i = 0; i < smp.size(); ++i) {
      const ToolState gun = nozzle.toolAxes(smp.q[i], smp.qd[i], smp.qdd[i], smp.qddd[i]);
      peakJerk = std::max(peakJerk, gun.j.norm());
      const double at = smp.s[Eigen::Index(i)];
      if (std::none_of(passes.begin(), passes.end(),
                       [&](const auto& p) { return at >= positions[p.first] && at <= positions[p.second]; }))
        continue;
      const double feed = std::abs(gun.v.x());
      low = std::min(low, feed);
      high = std::max(high, feed);
      ++over;
      if (std::abs(feed / speed - 1) <= 0.05) ++steady;
    }
    std::printf("%-11s %9.3f %14.1f..%.1f %19.1f%% %16.1f\n", controlled ? "controlled" : "joint",
                result.trajectory->duration(), 1000 * low, 1000 * high, 100.0 * steady / over, peakJerk);
  }
  return 0;
}
