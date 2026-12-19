// Arc welding: the first fillet seam of the welding demo. An air move from
// the ready pose, a lead-in onto the seam, 0.3 m of seam with a 2 mm weave
// at 12 mm/s, and a lead-out. The weld needs a steady travel speed along the
// seam: too slow and the bead grows, too fast and it thins.
//
// Three ways to time the same path (a cubic spline through the joint
// samples, at path positions that run in metres along the seam):
//
// - frame: the speed along the seam only (the torch frame's x axis) capped
//   at the travel speed, and the torch jerk on each axis, with vegam's
//   ToolVelocity and ToolJerk and callbacks in the torch frame's axes. The
//   weave on top does not slow the travel.
// - norm: the same limits on the TCP speed (world norm), vegam's
//   ToolVelocityNorm and ToolJerkNorm. The weave's side-to-side speed counts
//   against the cap, so the travel dips at every weave stroke.
// - joint: joint limits only, with the joint speeds scaled down on the seam
//   so that it takes as long as at the travel speed.
#include "common.hpp"

using namespace examples;
using namespace vegam::constraint;

int main() {
  const json data = loadData("arc_welding");
  const ToolPoint tcp(robotFromChain(data["robot"]));          // base to the wire tip
  const ToolPoint torch(robotFromChain(data["torch_frame"]));  // the same point, x along the seam
  const Vectors waypoints = toVectors(data["waypoints"]);
  const Vector positions = toVector(data["positions"]);  // m along the seam; air: m of TCP and 0.1 m per rad
  const double start = positions[0], end = positions[positions.size() - 1];
  double s0 = 0, s1 = 0;  // the welded part of the path
  for (const json& zone : data["zones"])
    if (zone["kind"] == "weld") s0 = zone["s0"], s1 = zone["s1"];

  const Vector velocity = (Vector(6) << 3.4, 3.05, 3.14, 6.28, 6.28, 9.6).finished();  // FANUC M-20iA
  const Vector acceleration = (Vector(6) << 7, 7, 8, 18, 18, 25).finished();
  const Vector jerk = (Vector(6) << 50, 50, 60, 150, 150, 220).finished();
  const double travel = 0.012;    // m/s along the seam with the arc on
  const double torchJerk = 5;     // m/s^3 on the seam
  const double margin = 0.003;    // m of path: the speed cap starts before the arc and ends after it
  const double OFF = 1e3;         // the factor that switches a limit off

  const auto path = vegam::PiecewisePolyPath::cubicSpline(waypoints, positions, {"not-a-knot", "not-a-knot"});

  // Grid: the waypoints, and a few points either side of the arc start and
  // stop, where the limits change.
  std::vector<double> g(positions.data(), positions.data() + positions.size());
  for (const double e : {s0, s1})
    for (const double d : {0.0005, 0.001, 0.002, 0.004}) g.insert(g.end(), {e - d, e + d});
  std::sort(g.begin(), g.end());
  std::vector<double> grid{start};
  for (const double x : g)
    if (x > grid.back() + 2e-4 && x < end - 2e-4) grid.push_back(x);
  grid.push_back(end);

  // joint: the factor on the joint speeds for which the seam takes as long
  // as at the travel speed, if the slowest joint sets the pace.
  double unitTime = 0;  // time on the seam at full joint speed
  for (Eigen::Index i = 1; i < positions.size(); ++i)
    if (positions[i] > s0 && positions[i - 1] < s1)
      unitTime += (waypoints[i] - waypoints[i - 1]).cwiseAbs().cwiseQuotient(velocity).maxCoeff();
  const double jointScale = std::min(1.0, unitTime * travel / (s1 - s0));

  const auto speedCap = zoneScale({{s0 - margin, s1 + margin, travel}}, start, end, OFF);
  const auto onSeam = zoneScale({{s0, s1, 1}}, start, end, OFF);

  std::printf("%-6s %9s %13s %22s %24s\n", "", "time [s]", "seam time [s]", "within 5% of travel",
              "travel min..max [mm/s]");
  for (const std::string mode : {"frame", "norm", "joint"}) {
    Constraints limits{std::make_shared<JointAcceleration>(acceleration), std::make_shared<JointJerk>(jerk)};
    if (mode == "joint")
      limits.push_back(
          std::make_shared<JointVelocity>(Limits(velocity).scaled(zoneScale({{s0, s1, jointScale}}, start, end, 1))));
    else
      limits.push_back(std::make_shared<JointVelocity>(velocity));
    if (mode == "frame") {
      // The cap on x only (axes {0}); the jerk limit on each of x, y and z.
      limits.push_back(std::make_shared<ToolVelocity>(torch.frameVelocity(), Limits(Vector::Ones(1)).scaled(speedCap),
                                                      ToolVelocity::Axes{0}));
      limits.push_back(
          std::make_shared<ToolJerk>(torch.frameJerk(), Limits(Vector::Constant(3, torchJerk)).scaled(onSeam)));
    } else if (mode == "norm") {
      limits.push_back(std::make_shared<ToolVelocityNorm>(tcp.velocity(), scaledLimit(1.0, speedCap)));
      limits.push_back(std::make_shared<ToolJerkNorm>(tcp.jerk(), scaledLimit(torchJerk, onSeam)));
    }
    vegam::PlanOptions options;
    options.algorithm = vegam::PlanOptions::Algorithm::TOPPRA3;
    options.gridpoints = Eigen::Map<const Vector>(grid.data(), static_cast<Eigen::Index>(grid.size()));
    const vegam::PlanResult result = planOrThrow(path, limits, options);
    const vegam::Parameterizer& trajectory = *result.trajectory;

    // Travel speed (along the seam) on 10 ms samples, weighted by the length welded.
    const Samples s = sample(trajectory, 0.01);
    double good = 0, total = 0, low = 1e9, high = 0;
    for (std::size_t i = 1; i < s.size(); ++i) {
      const auto k = static_cast<Eigen::Index>(i);
      if (s.s[k] < s0 || s.s[k] > s1) continue;
      const double speed = std::abs(torch.toolAxes(s.q[i], s.qd[i], s.qdd[i], s.qddd[i]).v.x());
      const double length = speed * (s.t[k] - s.t[k - 1]);
      total += length;
      if (std::abs(speed / travel - 1) <= 0.05) good += length;
      low = std::min(low, speed);
      high = std::max(high, speed);
    }
    std::printf("%-6s %9.3f %13.3f %21.1f%% %14.2f..%.2f\n", mode.c_str(), trajectory.duration(),
                trajectory.timeAtPathPosition(s1) - trajectory.timeAtPathPosition(s0), 100 * good / total,
                1000 * low, 1000 * high);
  }
  std::printf("\nAt 12 mm/s the 0.3 m seam takes 25 s.\n");
  return 0;
}
