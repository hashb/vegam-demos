// Two-robot sync: two UR5s carry one rigid panel, 0.8 m between their
// grippers, through six panel poses. Arm B is limited to 80 % of arm A's joint
// speed, acceleration and jerk. The panel tolerates a few millimetres of change
// in the distance between the grippers, so the two arms must move in step.
//
// Four ways to time the same two joint paths:
//
// - coupled: one 12-joint blended path (arm A's joints, then arm B's) with
//   both arms' limits. One path position drives both arms, so they stay in
//   step everywhere.
// - step synced: each segment between two panel poses is planned for each arm;
//   the faster arm is stretched to the slower one's time (PlanOptions::duration),
//   so both arms reach every panel pose together, but not in step in between.
// - end synced: each arm's whole path is planned, the faster one stretched to
//   the slower one's time: they start and stop together, and nothing else.
// - independent: each arm as fast as it can go.
#include "common.hpp"

using namespace examples;
using namespace vegam::constraint;

namespace {

const Vector VELOCITY = (Vector(6) << 3.15, 3.15, 3.15, 3.2, 3.2, 3.2).finished();
const Vector ACCELERATION = (Vector(6) << 8, 8, 10, 15, 15, 15).finished();
const Vector JERK = (Vector(6) << 80, 80, 100, 150, 150, 150).finished();
constexpr double ARM_B_SPEED = 0.8;  // of arm A's limits
constexpr double BLEND = 0.05;       // rad
constexpr double TICK = 0.004;       // s, controller period

// Joint velocity, acceleration and jerk limits of one arm (scale 1) or of both
// arms stacked into 12 joints.
Constraints jointLimits(double scale) {
  return {std::make_shared<JointVelocity>(scale * VELOCITY), std::make_shared<JointAcceleration>(scale * ACCELERATION),
          std::make_shared<JointJerk>(scale * JERK)};
}

Constraints coupledLimits() {
  auto stack = [](const Vector& limit) {
    return (Vector(12) << limit, ARM_B_SPEED * limit).finished();
  };
  return {std::make_shared<JointVelocity>(stack(VELOCITY)), std::make_shared<JointAcceleration>(stack(ACCELERATION)),
          std::make_shared<JointJerk>(stack(JERK))};
}

// A trajectory through the waypoints, time optimal or stretched to `duration`.
struct Plan {
  Vector waypointPositions;  // path position of each waypoint
  vegam::PlanResult result;
  const vegam::Parameterizer& trajectory() const { return *result.trajectory; }
  double duration() const { return result.trajectory->duration(); }
  // Time at which the arm reaches waypoint `i`.
  double timeAt(std::size_t i) const {
    return trajectory().timeAtPathPosition(waypointPositions[static_cast<Eigen::Index>(i)]);
  }
};

Plan plan(const Vectors& waypoints, double blend, const Constraints& limits, double duration = 0) {
  const auto path = vegam::PiecewisePolyPath::blendedWaypoints(waypoints, Vector::Constant(1, blend));
  vegam::PlanOptions options;
  options.cycle_time = TICK;
  options.duration = duration;  // 0: as fast as the limits allow
  return {path->waypointPositions(), planOrThrow(path, limits, options)};
}

// Plans both arms and stretches the faster one to the slower one's time.
std::pair<Plan, Plan> planTogether(const Vectors& a, const Vectors& b, double blend) {
  Plan pa = plan(a, blend, jointLimits(1)), pb = plan(b, blend, jointLimits(ARM_B_SPEED));
  const double duration = std::max(pa.duration(), pb.duration());
  if (pa.duration() < duration - 1e-4) pa = plan(a, blend, jointLimits(1), duration);
  if (pb.duration() < duration - 1e-4) pb = plan(b, blend, jointLimits(ARM_B_SPEED), duration);
  return {std::move(pa), std::move(pb)};
}

// Joint positions of an arm at time t (held at the end once done): the joints
// [first, first + 6) of a trajectory.
using Motion = std::function<Vector(double)>;
Motion arm(const vegam::Parameterizer& trajectory, Eigen::Index first = 0) {
  return [&trajectory, first](double t) {
    return Vector(trajectory.evalSingle(std::min(t, trajectory.duration()), 0).segment(first, 6));
  };
}

// What the panel sees.
struct Report {
  double durationA = 0, durationB = 0;
  double spanError = 0;  // largest change of the distance between the grippers [m]
  double skew = 0;       // largest time between the arms reaching the same panel pose [s]

  // Samples two arm motions over `duration` seconds every 8 ms.
  void addSpan(const RobotModel& robotA, const RobotModel& robotB, double gripSpan, const Motion& a, const Motion& b,
               double duration) {
    const auto n = static_cast<int>(std::ceil(duration / 0.008));
    for (int i = 0; i <= n; ++i) {
      const double t = std::min(duration, 0.008 * i);
      const double span = (robotA.toolPose(a(t)).p - robotB.toolPose(b(t)).p).norm();
      spanError = std::max(spanError, std::abs(span - gripSpan));
    }
  }
};

}  // namespace

int main() {
  const json data = loadData("two_robot_sync");
  // World to the gripper of each arm.
  const RobotModel robotA = robotFromChain(data["robot_a"]), robotB = robotFromChain(data["robot_b"]);
  const double gripSpan = data["grip_span"];
  const Vectors waypointsA = toVectors(data["waypoints_a"]), waypointsB = toVectors(data["waypoints_b"]);
  const std::vector<std::size_t> sync = data["sync"];  // waypoint index of each panel pose

  std::vector<std::pair<std::string, Report>> reports;

  // Coupled: one path in 12 joints.
  {
    Vectors both;
    for (std::size_t i = 0; i < waypointsA.size(); ++i)
      both.push_back((Vector(12) << waypointsA[i], waypointsB[i]).finished());
    const Plan coupled = plan(both, BLEND, coupledLimits());
    Report r{coupled.duration(), coupled.duration()};
    r.addSpan(robotA, robotB, gripSpan, arm(coupled.trajectory(), 0), arm(coupled.trajectory(), 6), r.durationA);
    reports.emplace_back("coupled", r);
  }

  // Step synced: segment by segment, a tighter blend inside each segment.
  {
    Report r;
    std::printf("step synced segments, arm A / arm B time optimal [s]:");
    for (std::size_t k = 0; k + 1 < sync.size(); ++k) {
      const auto first = static_cast<std::ptrdiff_t>(sync[k]), last = static_cast<std::ptrdiff_t>(sync[k + 1]) + 1;
      const Vectors a(waypointsA.begin() + first, waypointsA.begin() + last);
      const Vectors b(waypointsB.begin() + first, waypointsB.begin() + last);
      std::printf("  %.3f / %.3f", plan(a, std::min(BLEND, 0.03), jointLimits(1)).duration(),
                  plan(b, std::min(BLEND, 0.03), jointLimits(ARM_B_SPEED)).duration());
      const auto [pa, pb] = planTogether(a, b, std::min(BLEND, 0.03));
      r.durationA += pa.duration();
      r.durationB += pb.duration();
      r.addSpan(robotA, robotB, gripSpan, arm(pa.trajectory()), arm(pb.trajectory()), pa.duration());
    }
    std::printf("\n\n");
    reports.emplace_back("step synced", r);
  }

  // End synced and independent: whole paths.
  for (const bool stretch : {true, false}) {
    const auto [pa, pb] = stretch ? planTogether(waypointsA, waypointsB, BLEND)
                                  : std::pair{plan(waypointsA, BLEND, jointLimits(1)),
                                              plan(waypointsB, BLEND, jointLimits(ARM_B_SPEED))};
    Report r{pa.duration(), pb.duration()};
    r.addSpan(robotA, robotB, gripSpan, arm(pa.trajectory()), arm(pb.trajectory()),
              std::max(r.durationA, r.durationB));
    for (const std::size_t i : sync) r.skew = std::max(r.skew, std::abs(pa.timeAt(i) - pb.timeAt(i)));
    reports.emplace_back(stretch ? "end synced" : "independent", r);
  }

  std::printf("%-12s %9s %10s %10s %17s %16s %15s\n", "", "time [s]", "arm A [s]", "arm B [s]", "arrival gap [ms]",
              "span error [mm]", "pose skew [ms]");
  for (const auto& [name, r] : reports)
    std::printf("%-12s %9.3f %10.3f %10.3f %17.0f %16.2f %15.0f\n", name.c_str(), std::max(r.durationA, r.durationB),
                r.durationA, r.durationB, 1000 * std::abs(r.durationA - r.durationB), 1000 * r.spanError,
                1000 * r.skew);
}
