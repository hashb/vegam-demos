// Robot milling: a UR5 with a spindle mills six passes across a block. A
// robot arm is compliant: the cutting force, which grows with the feed rate,
// pushes the cutter off the programmed path by the joint compliance seen at
// the cutter, C = J K^-1 J^T. The deflection must stay within 0.135 mm.
//
// Three ways to time the same blended path (TOPPRA, second order):
//
// - fixed fast: the full feed rate, 88 mm/s, on every pass.
// - fixed safe: one feed rate, low enough for the softest pose of the
//   whole program.
// - adaptive: the full feed rate, and ToolDeflection (a constraint written
//   for the demos, ../../ext/tool_deflection.hpp) slows the cut only where
//   the arm is soft.
//
// The feed rate is a limit on the spindle's speed along its own x axis (the
// feed direction), with vegam's ToolVelocity and a callback in the tool
// frame. All three include joint torque limits with the torque that resists
// the cutting force (CuttingTorque, from the same header).
#include "common.hpp"
#include "tool_deflection.hpp"

using namespace examples;
using namespace vegam::constraint;
using vegam_ext::CutterCompliance;

const Vector velocity = (Vector(6) << 3.15, 3.15, 3.15, 3.2, 3.2, 3.2).finished();
const Vector acceleration = (Vector(6) << 8, 8, 10, 15, 15, 15).finished();
const Vector torque = (Vector(6) << 150, 150, 150, 28, 28, 28).finished();             // N m, rated
const Vector stiffness = (Vector(6) << 4e5, 4e5, 4e5, 7.3e4, 7.3e4, 7.3e4).finished();  // N m/rad
const double cuttingCoefficient = 1350;  // N per m/s of feed
const double tolerance = 0.135e-3;       // m, cutter deflection
const double maxFeed = 0.088;            // m/s
const double airSpeed = 0.55;            // m/s, spindle speed off the cut
const double cycle = 0.008;              // s, controller period

int main() {
  const json data = loadData("robot_milling");
  const RobotModel robot = robotFromChain(data["robot"]);  // base to the cutter tip, x along the feed
  const ToolPoint spindle(robot);
  const auto cutter = std::make_shared<const CutterCompliance>(robot, stiffness, cuttingCoefficient);
  const auto path =
      vegam::PiecewisePolyPath::blendedWaypoints(toVectors(data["waypoints"]),
                                                 Vector::Constant(1, data["blend"].get<double>()));
  const Vector knots = path->waypointPositions();
  const double start = path->pathInterval()[0], end = path->pathInterval()[1];

  // Each pass: the cutter ramps into the material, cuts, and ramps out.
  // Engagement 0..1 along the path, and the feed limit near the passes.
  std::vector<double> engagementS, engagementV, feedS, feedV;
  for (const json& pass : data["passes"]) {  // waypoint indices: ramp start, cut start, cut end, ramp end
    const double rampIn = knots[pass[0].get<int>()], cutIn = knots[pass[1].get<int>()];
    const double cutOut = knots[pass[2].get<int>()], rampOut = knots[pass[3].get<int>()];
    engagementS.insert(engagementS.end(), {rampIn, cutIn, cutOut, rampOut});
    engagementV.insert(engagementV.end(), {0, 1, 1, 0});
    feedS.insert(feedS.end(), {std::max(start, rampIn - 0.025), rampIn, rampOut, std::min(end, rampOut + 0.025)});
  }
  const auto engagement = piecewiseLinear(engagementS, engagementV);

  // Fixed safe feed: the worst deflection per unit of feed over the cuts,
  // at points about 0.004 apart along the path.
  double worst = 0;
  const int count = static_cast<int>(std::ceil((end - start) / 0.004));
  for (int i = 0; i <= count; ++i) {
    const double s = start + (end - start) * i / count;
    if (engagement(s) <= 0) continue;
    const Vector q = path->evalSingle(s, 0), qs = path->evalSingle(s, 1);  // q'(s): motion per unit s'
    const double deflection = cutter->displacement(q, qs, engagement(s)).norm();
    const double feed = std::abs(spindle.frameVelocity()(q, qs)[0]);
    if (feed > 1e-9) worst = std::max(worst, deflection / feed);
  }
  const double safeFeed = std::min(maxFeed, 0.995 * tolerance / worst);

  std::printf("Fixed safe feed: %.1f mm/s\n\n", 1000 * safeFeed);
  std::printf("%-11s %9s %16s %19s %12s\n", "", "time [s]", "cutting time [s]", "max deflection [mm]", "peak torque");
  for (const std::string mode : {"fixed fast", "fixed safe", "adaptive"}) {
    const double feed = mode == "fixed safe" ? safeFeed : maxFeed;
    std::vector<double> scale;  // the feed limit near the passes, the air speed elsewhere
    for (std::size_t i = 0; i < feedS.size(); i += 4)
      scale.insert(scale.end(), {airSpeed / feed, 1, 1, airSpeed / feed});
    Constraints limits{std::make_shared<JointVelocity>(velocity),
                       std::make_shared<JointAcceleration>(acceleration),
                       std::make_shared<ToolVelocityNorm>(spindle.velocity(), airSpeed),
                       std::make_shared<ToolAccelerationNorm>(spindle.acceleration(), 2.5),
                       std::make_shared<ToolVelocity>(
                           spindle.frameVelocity(),
                           Limits(Vector::Constant(1, feed)).scaled(piecewiseLinear(feedS, scale)),
                           ToolVelocity::Axes{0}),
                       std::make_shared<vegam_ext::CuttingTorque>(cutter, -torque, torque, engagement)};
    if (mode == "adaptive")
      limits.push_back(std::make_shared<vegam_ext::ToolDeflection>(cutter, tolerance, engagement));
    vegam::PlanOptions options;
    options.algorithm = vegam::PlanOptions::Algorithm::TOPPRA;
    options.cycle_time = cycle;
    const vegam::PlanResult result = planOrThrow(path, limits, options);
    const vegam::Parameterizer& trajectory = *result.trajectory;

    double cutting = 0;
    for (std::size_t i = 0; i < engagementS.size(); i += 4)
      cutting += trajectory.timeAtPathPosition(engagementS[i + 2]) - trajectory.timeAtPathPosition(engagementS[i + 1]);
    const Samples s = sample(trajectory, cycle);
    double deflection = 0, peakTorque = 0;
    for (std::size_t i = 0; i < s.size(); ++i) {
      const double e = engagement(s.s[Eigen::Index(i)]);
      deflection = std::max(deflection, cutter->displacement(s.q[i], s.qd[i], e).norm());
      const Vector tau = robot.inverseDynamics(s.q[i], s.qd[i], s.qdd[i]) + cutter->processTorque(s.q[i], s.qd[i], e);
      peakTorque = std::max(peakTorque, tau.cwiseAbs().cwiseQuotient(torque).maxCoeff());
    }
    std::printf("%-11s %9.3f %16.3f %19.4f %12.2f\n", mode.c_str(), trajectory.duration(), cutting,
                1000 * deflection, peakTorque);
  }
  return 0;
}
