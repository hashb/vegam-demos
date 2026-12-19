// Machine tending: a UR5 loads blanks into a CNC machine and unloads the
// finished parts, in six moves per cycle. Each move is a blended path timed
// with joint limits, joint torque limits (with the 2.5 kg blank in the
// gripper when it carries one), and TCP speed and acceleration limits that
// drop to a crawl inside the machine's doorway.
//
// One move runs while the CNC machines the part: the robot only has to be
// back at the door when the shutter opens again, 4.8 s later. vegam's
// `duration` option stretches that move to exactly 4.8 s instead of rushing
// it and waiting: same cycle time, a gentler move.
#include "common.hpp"

using namespace examples;
using namespace vegam::constraint;

const Vector velocity = (Vector(6) << 3.15, 3.15, 3.15, 3.2, 3.2, 3.2).finished();
const Vector acceleration = (Vector(6) << 8, 8, 10, 15, 15, 15).finished();
const Vector jerk = (Vector(6) << 80, 80, 100, 150, 150, 150).finished();
const Vector torque = (Vector(6) << 150, 150, 150, 28, 28, 28).finished();  // N m, rated
const double freeSpeed = 1.35, freeAcceleration = 4;   // TCP, m/s and m/s^2
const double slowSpeed = 0.22, slowAcceleration = 0.75;  // TCP in the doorway
const double blankMass = 2.5, blankRadius = 0.071, blankHeight = 0.045;  // kg, m
const double machineCycle = 4, doorTime = 0.4;  // s
const double gripDwell = 0.144;                 // s, to close or open the gripper
const double tick = 0.004;                      // s, controller period

// A limit at `slow` in the doorway spans [lo, hi] and at `fast` elsewhere,
// ramped over 0.06 of path either side: given as the slow value and a scale.
ScalarLimitFn doorwayScale(const json& spans, double start, double end, double slow, double fast) {
  std::vector<double> s, v;
  for (const json& span : spans) {
    const double lo = span[0], hi = span[1];
    if (lo > start) s.push_back(std::max(start, lo - 0.06)), v.push_back(fast / slow);
    s.insert(s.end(), {lo, hi});
    v.insert(v.end(), {1, 1});
    if (hi < end) s.push_back(std::min(end, hi + 0.06)), v.push_back(fast / slow);
  }
  return piecewiseLinear(s, v);
}

struct Peaks {
  double torque = 0, acceleration = 0;  // largest torque ratio and TCP acceleration
};

Peaks peaks(const vegam::Parameterizer& trajectory, const RobotModel& model, const ToolPoint& tcp) {
  const Samples s = sample(trajectory, tick);
  Peaks p;
  for (std::size_t i = 0; i < s.size(); ++i) {
    p.torque = std::max(p.torque,
                        model.inverseDynamics(s.q[i], s.qd[i], s.qdd[i]).cwiseAbs().cwiseQuotient(torque).maxCoeff());
    p.acceleration = std::max(p.acceleration, tcp.world(s.q[i], s.qd[i], s.qdd[i], s.qddd[i]).a.norm());
  }
  return p;
}

int main() {
  const json data = loadData("machine_tending");
  const RobotModel robot = robotFromChain(data["robot"]);  // UR5 and gripper, base to the TCP
  const ToolPoint tcp(robot);
  const double paceTo = machineCycle + 2 * doorTime;  // the shutter closes, the CNC runs, the shutter opens

  double cycle = 0, idle = 0;
  std::printf("%-17s %7s %9s %12s %20s\n", "move", "blank", "time [s]", "peak torque", "peak TCP acc [m/s2]");
  for (const json& move : data["moves"]) {
    RobotModel model = robot;
    if (move["loaded"]) {  // a solid cylinder in the gripper
      const double transverse = blankMass * (3 * blankRadius * blankRadius + blankHeight * blankHeight) / 12;
      model.setPayload(blankMass, Vec3(0, 0, blankHeight / 2),
                       Vec3(transverse, transverse, blankMass * blankRadius * blankRadius / 2).asDiagonal());
    }
    const auto path =
        vegam::PiecewisePolyPath::blendedWaypoints(toVectors(move["waypoints"]),
                                                   Vector::Constant(1, data["blend"].get<double>()));
    const double start = path->pathInterval()[0], end = path->pathInterval()[1];
    const json& spans = move["slow_spans"];
    Constraints limits{
        std::make_shared<JointVelocity>(velocity), std::make_shared<JointAcceleration>(acceleration),
        std::make_shared<JointJerk>(jerk),
        std::make_shared<JointTorque>(
            [model](const Vector& q, const Vector& qd, const Vector& qdd) { return model.inverseDynamics(q, qd, qdd); },
            torque)};
    if (spans.empty()) {
      limits.push_back(std::make_shared<ToolVelocityNorm>(tcp.velocity(), freeSpeed));
      limits.push_back(std::make_shared<ToolAccelerationNorm>(tcp.acceleration(), freeAcceleration));
    } else {
      limits.push_back(std::make_shared<ToolVelocityNorm>(
          tcp.velocity(), scaledLimit(slowSpeed, doorwayScale(spans, start, end, slowSpeed, freeSpeed))));
      limits.push_back(std::make_shared<ToolAccelerationNorm>(
          tcp.acceleration(),
          scaledLimit(slowAcceleration, doorwayScale(spans, start, end, slowAcceleration, freeAcceleration))));
    }

    vegam::PlanOptions options;
    options.cycle_time = tick;  // whole controller ticks
    const vegam::PlanResult fastest = planOrThrow(path, limits, options);
    const Peaks p = peaks(*fastest.trajectory, model, tcp);
    const std::string name = move["name"];
    std::printf("%-17s %7s %9.3f %12.2f %20.2f\n", name.c_str(), move["loaded"] ? "yes" : "",
                fastest.trajectory->duration(), p.torque, p.acceleration);
    cycle += fastest.trajectory->duration();
    if (name == "Load blank" || name == "Enter CNC" || name == "Unload part" || name == "Return to infeed")
      cycle += gripDwell;

    if (move["paced"]) {
      // The same move, timed to take exactly as long as the machine.
      options.duration = paceTo;
      const vegam::PlanResult paced = planOrThrow(path, limits, options);
      const Peaks q = peaks(*paced.trajectory, model, tcp);
      std::printf("%-17s %7s %9.3f %12.2f %20.2f\n", "  paced to CNC", "", paced.trajectory->duration(), q.torque,
                  q.acceleration);
      idle = std::max(0.0, paceTo - fastest.trajectory->duration());
      cycle += idle;
    }
  }
  std::printf("\nCycle: %.3f s. At full speed the robot waits %.3f s for the CNC; paced, it never stops.\n", cycle,
              idle);
  return 0;
}
