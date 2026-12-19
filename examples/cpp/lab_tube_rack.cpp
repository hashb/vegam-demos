// Lab transport, tube rack: carry a rack of open tubes on a tray to an
// analyzer without the rack sliding or the liquid sloshing out.
//
// A loose object stays on the tray while the tray's acceleration minus
// gravity, in the tray's own axes, stays inside the friction cone
// |f_xy| <= mu f_z. TrayFriction (ext/tray_friction.hpp) is a new
// vegam::LinearConstraint for that cone; a ToolJerkNorm limit keeps the
// acceleration from changing abruptly. On the empty return both are
// relaxed with a scale along the path.
#include "common.hpp"
#include "tray_friction.hpp"

using namespace examples;

int main() {
  const json data = loadData("lab_tube_rack");
  const RobotModel tcp = robotFromChain(data["robot"]);  // base to the gripper TCP
  const RobotModel tray = robotFromChain(data["tray"]);  // base to the tray centre, z up
  const ToolPoint tool(tcp);

  const double friction = 0.19;  // rack on the tray
  const double toolJerk = 9;     // m/s^3
  const double emptyScale = 16;  // relax both limits on the empty return

  const Vector velocity = (Vector(6) << 3.15, 3.15, 3.15, 3.2, 3.2, 3.2).finished();
  const Vector acceleration = (Vector(6) << 8, 8, 10, 15, 15, 15).finished();
  const Vector jerk = (Vector(6) << 80, 80, 100, 150, 150, 150).finished();
  vegam::PlanOptions options;
  options.cycle_time = 0.004;

  std::printf("%-12s %-7s %9s %15s %16s\n", "", "move", "time [s]", "friction used", "tool jerk [m/s3]");
  for (const bool protect : {false, true}) {
    for (const std::string move : {"carry", "return"}) {
      const bool carrying = move == "carry";
      const auto path = vegam::PiecewisePolyPath::blendedWaypoints(
          toVectors(data["moves"][move]["waypoints"]), Vector::Constant(1, 0.075));

      Constraints limits{std::make_shared<vegam::constraint::JointVelocity>(velocity),
                         std::make_shared<vegam::constraint::JointAcceleration>(acceleration),
                         std::make_shared<vegam::constraint::JointJerk>(jerk)};
      if (protect) {
        // The scale multiplies the limit at each path position: 1 while
        // carrying, 16 on the way back. Any function of the position works.
        const double factor = carrying ? 1 : emptyScale;
        const vegam::constraint::ScalarLimitFn scale = [factor](double) { return factor; };
        limits.push_back(std::make_shared<vegam::constraint::ToolJerkNorm>(
            tool.jerk(), vegam::constraint::scaledLimit(toolJerk, scale)));
        limits.push_back(std::make_shared<vegam_ext::TrayFriction>(tray, friction, scale));
      }
      const vegam::PlanResult result = planOrThrow(path, limits, options);

      // Friction used: tangential over the most friction can hold (1 = sliding).
      const Samples s = sample(*result.trajectory, options.cycle_time);
      double used = 0, peakJerk = 0;
      for (std::size_t i = 0; i < s.size(); ++i) {
        const Vec3 f = tray.toolMotion(s.q[i], s.qd[i], s.qdd[i]).a;  // per unit mass, tray axes
        used = std::max(used, f.head<2>().norm() / std::max(friction * f.z(), 1e-9));
        peakJerk = std::max(peakJerk, tool.world(s.q[i], s.qd[i], s.qdd[i], s.qddd[i]).j.norm());
      }
      std::printf("%-12s %-7s %9.3f %15.2f %16.1f\n", protect ? "tray limits" : "joints only", move.c_str(),
                  result.trajectory->duration(), used, peakJerk);
    }
  }
  return 0;
}
