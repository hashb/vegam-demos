// Palletizing: a UR5 with a four-cup vacuum gripper carries a 7 kg case
// from a conveyor to a pallet, then returns empty. Three ways to time the
// same two moves:
//
// - torque + grip: joint torque limits from the robot's dynamics with the
//   case on the gripper (RNEA from ext/robot_model.hpp, as the callback of
//   vegam's JointTorque), and the suction cups' pull and shear limits
//   (SuctionGrip, a new constraint in ext/suction_grip.hpp). Each case and
//   placement gets the speed it can take.
// - fixed: joint acceleration and jerk limits scaled down once, by the
//   largest factor that keeps this case within the torque and grip limits.
//   The usual way: every case moves at the speed of the worst one.
// - untuned: the robot's fastest joint limits, unaware of the payload.
//
// The straight moves up from the conveyor and down onto the pallet keep the
// cup speed at 0.5 m/s.
#include "common.hpp"
#include "suction_grip.hpp"

using namespace examples;
using namespace vegam::constraint;

// Joint limits of the cell: datasheet speeds, and the fastest accelerations
// and jerks of a well-tuned cell with a light tool.
const Vector kVelocity = (Vector(6) << 3.15, 3.15, 3.15, 3.2, 3.2, 3.2).finished();
const Vector kAcceleration = (Vector(6) << 14, 14, 16, 24, 24, 24).finished();
const Vector kJerk = (Vector(6) << 140, 140, 160, 240, 240, 240).finished();
const Vector kTorque = (Vector(6) << 150, 150, 150, 28, 28, 28).finished();  // N m, rated
const double kMass = 7;            // kg, the case
const double kPull = 45, kShear = 22;  // N per cup
const double kLinearSpeed = 0.5;   // m/s, straight up and down
const double kDwell = 0.35;        // s, vacuum on and off

enum class Mode { TorqueGrip, Fixed, Untuned };

struct Move {
  vegam::PiecewisePolyPathPtr path;
  std::vector<Zone> straight;  // path positions of the straight moves
  bool carrying;
};

struct Timed {
  double duration, torque, grip;  // peak ratios to the limits
};

Move loadMove(const json& move, bool carrying) {
  Move m{vegam::PiecewisePolyPath::blendedWaypoints(toVectors(move["waypoints"]), Vector::Constant(1, 0.1)), {},
         carrying};
  const Vector sw = m.path->waypointPositions();
  for (std::size_t i = 0; i < move["segments"].size(); ++i)
    if (move["segments"][i]["linear"]) m.straight.push_back({sw[Eigen::Index(i)], sw[Eigen::Index(i) + 1], 1});
  return m;
}

// Plan one move and measure the peak torque and grip ratios on samples `dt` apart.
Timed planMove(const Move& move, const RobotModel& robot, Mode mode, double k, double dt) {
  RobotModel model = robot;  // with the case on the gripper, or empty
  if (move.carrying) {
    const double l = 0.24, w = 0.16, h = 0.14;  // case size [m]; z points into the case
    model.setPayload(kMass, Vec3(0, 0, h / 2),
                     Vec3(kMass * (w * w + h * h) / 12, kMass * (l * l + h * h) / 12, kMass * (l * l + w * w) / 12)
                         .asDiagonal());
  }
  const std::vector<Eigen::Vector2d> cups{{0.07, 0.045}, {0.07, -0.045}, {-0.07, 0.045}, {-0.07, -0.045}};
  const auto grip = std::make_shared<const vegam_ext::SuctionGripModel>(model, cups, kPull, kShear);
  const auto inverseDynamics = [model](const Vector& q, const Vector& qd, const Vector& qdd) {
    return model.inverseDynamics(q, qd, qdd);
  };

  const vegam::Bound interval = move.path->pathInterval();
  const double scale = mode == Mode::Fixed ? k : 1;
  Constraints limits{
      std::make_shared<JointVelocity>(kVelocity),
      std::make_shared<JointAcceleration>(Vector(kAcceleration * scale)),
      std::make_shared<JointJerk>(Vector(kJerk * scale)),
      // Cup speed on the straight moves only (100 times the limit elsewhere).
      std::make_shared<ToolVelocityNorm>(
          ToolPoint(model).velocity(),
          scaledLimit(kLinearSpeed, zoneScale(move.straight, interval[0], interval[1], 100)))};
  if (mode == Mode::TorqueGrip) {
    limits.push_back(std::make_shared<JointTorque>(inverseDynamics, kTorque));
    if (move.carrying) limits.push_back(std::make_shared<vegam_ext::SuctionGrip>(grip));
  }
  vegam::PlanOptions options;
  options.algorithm = vegam::PlanOptions::Algorithm::TOPPRA3;
  const vegam::PlanResult result = planOrThrow(move.path, limits, options);

  const Samples s = sample(*result.trajectory, dt);
  Timed out{result.trajectory->duration(), 0, 0};
  for (std::size_t i = 0; i < s.size(); ++i) {
    const Vector tau = inverseDynamics(s.q[i], s.qd[i], s.qdd[i]);
    out.torque = std::max(out.torque, tau.cwiseAbs().cwiseQuotient(kTorque).maxCoeff());
    if (move.carrying) out.grip = std::max(out.grip, grip->ratios(s.q[i], s.qd[i], s.qdd[i]).maxCoeff());
  }
  return out;
}

int main() {
  const json data = loadData("palletizing");
  const RobotModel robot = robotFromChain(data["robot"]);  // UR5 and gripper, base to the cup faces
  const Move carry = loadMove(data["moves"]["carry"], true), back = loadMove(data["moves"]["return"], false);

  // Fixed limits: the largest factor k on the joint acceleration and jerk
  // limits for which both moves stay within the torque and grip limits.
  const auto worst = [&](double k) {
    const Timed a = planMove(carry, robot, Mode::Fixed, k, 0.01), b = planMove(back, robot, Mode::Fixed, k, 0.01);
    return std::max({a.torque, a.grip, b.torque});
  };
  double lo = 0.02, hi = 1;
  if (worst(hi) <= 1) lo = hi;
  for (int i = 0; i < 9 && lo < hi; ++i) {
    const double mid = std::sqrt(lo * hi);
    (worst(mid) <= 1 ? lo : hi) = mid;
  }

  std::printf("Fixed limits: %.2f x the joint acceleration and jerk limits\n\n", lo);
  std::printf("%-15s %10s %10s %11s %12s %10s\n", "", "cycle [s]", "carry [s]", "return [s]", "peak torque",
              "peak grip");
  for (const auto& [mode, name] : {std::pair{Mode::TorqueGrip, "torque + grip"}, std::pair{Mode::Fixed, "fixed"},
                                   std::pair{Mode::Untuned, "untuned"}}) {
    const Timed a = planMove(carry, robot, mode, lo, 0.004), b = planMove(back, robot, mode, lo, 0.004);
    std::printf("%-15s %10.3f %10.3f %11.3f %12.2f %10.2f\n", name, a.duration + b.duration + kDwell, a.duration,
                b.duration, std::max(a.torque, b.torque), a.grip);
  }
  std::printf("\nRatios above 1 exceed a motor's rated torque or pull a cup off the case.\n");
  return 0;
}
