// Lab transport, pipette transfer: carry a pipette full of water from one
// beaker to another without shaking a drop off its tip.
//
// The same blended path is timed twice: with joint limits only, and with a
// limit on the jerk of the glass nozzle tip, 0.5 m below the flange
// (ToolJerkNorm). The tip limit takes a callback that gives the tip's jerk
// from the joint motion: here, from a RobotModel whose tool frame is the tip.
#include "common.hpp"

using namespace examples;

int main() {
  const json data = loadData("lab_pipette");
  const RobotModel robot = robotFromChain(data["robot"]);  // base to the nozzle tip
  const ToolPoint tip(robot);

  // Straight lines between the waypoints, with corners rounded within 0.05 rad.
  const auto path = vegam::PiecewisePolyPath::blendedWaypoints(toVectors(data["waypoints"]), Vector::Constant(1, 0.05));

  // UR5 joint limits of the demos.
  const Vector velocity = (Vector(6) << 3.15, 3.15, 3.15, 3.2, 3.2, 3.2).finished();
  const Vector acceleration = (Vector(6) << 8, 8, 10, 15, 15, 15).finished();
  const Vector jerk = (Vector(6) << 80, 80, 100, 150, 150, 150).finished();
  const double tipJerk = 12;  // m/s^3

  vegam::PlanOptions options;
  options.cycle_time = 0.004;  // round the duration up to whole 4 ms controller ticks

  std::printf("%-22s %9s %16s %16s\n", "", "time [s]", "tip jerk [m/s3]", "tip acc [m/s2]");
  for (const bool limitTip : {false, true}) {
    Constraints limits{std::make_shared<vegam::constraint::JointVelocity>(velocity),
                       std::make_shared<vegam::constraint::JointAcceleration>(acceleration),
                       std::make_shared<vegam::constraint::JointJerk>(jerk)};
    if (limitTip) limits.push_back(std::make_shared<vegam::constraint::ToolJerkNorm>(tip.jerk(), tipJerk));

    const vegam::PlanResult result = planOrThrow(path, limits, options);

    // Check the tip on the 4 ms samples the controller would get.
    const Samples s = sample(*result.trajectory, options.cycle_time);
    double peakJerk = 0, peakAcceleration = 0;
    for (std::size_t i = 0; i < s.size(); ++i) {
      const ToolState state = tip.world(s.q[i], s.qd[i], s.qdd[i], s.qddd[i]);
      peakJerk = std::max(peakJerk, state.j.norm());
      peakAcceleration = std::max(peakAcceleration, state.a.norm());
    }
    std::printf("%-22s %9.3f %16.1f %16.2f\n", limitTip ? "tip jerk <= 12 m/s3" : "joint limits only",
                result.trajectory->duration(), peakJerk, peakAcceleration);
  }
  return 0;
}
