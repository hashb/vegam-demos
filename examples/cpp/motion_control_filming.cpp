// Motion-control filming: a UR5 carries a camera around a cup of milk for a
// slow-motion shot. A strawberry is dropped into the milk, and the camera
// must pass the hero pose exactly when it splashes, 0.95 s after the cue,
// while keeping the splash sharp.
//
// The camera move is one cubic spline. Three plans of it:
//
// - fastest: as fast as the limits allow. Besides the joint limits: the
//   camera's jerk (ToolJerkNorm), its angular velocity and acceleration
//   (ToolVelocity and ToolAcceleration with callbacks for the camera's
//   rotation), and the speed of the splash across the image, 430 px/s
//   (ImageVelocity, ../../ext/image_velocity.hpp).
// - timed: the same limits, stretched with vegam's `duration` option so the
//   camera reaches the hero pose at the cue time. vegam slows a plan down
//   uniformly, so the hero pose moves in proportion to the duration.
// - joints only: joint limits alone, for comparison.
#include "common.hpp"
#include "image_velocity.hpp"

using namespace examples;
using namespace vegam::constraint;

int main() {
  const json data = loadData("motion_control_filming");
  const RobotModel robot = robotFromChain(data["robot"]);  // base to the camera: z along the optical axis
  const ToolPoint camera(robot);
  const json& in = data["intrinsics"];
  const auto pinhole = std::make_shared<vegam_ext::PinholeCamera>(robot, in["fx"], in["fy"], in["cx"], in["cy"]);
  std::vector<Vec3> points;  // the splash and the rim of the cup, world frame
  for (const json& p : data["points"]) points.push_back(toVec3(p));
  const double hero = data["hero"];  // path position of the hero pose
  const auto path = vegam::PiecewisePolyPath::cubicSpline(toVectors(data["waypoints"]), toVector(data["positions"]),
                                                          {"not-a-knot", "not-a-knot"});

  const Vector velocity = (Vector(6) << 3.15, 3.15, 3.15, 3.2, 3.2, 3.2).finished();
  const Vector acceleration = (Vector(6) << 12, 12, 14, 20, 20, 20).finished();
  const Vector jerk = (Vector(6) << 120, 120, 140, 200, 200, 200).finished();
  const double cameraJerk = 24;                      // m/s^3
  const double angularSpeed = 1.8;                   // rad/s about each camera axis
  const double angularAcceleration = 7;              // rad/s^2 about each camera axis
  const double pixelSpeed = 430;                     // px/s
  const double cue = 0.95;                           // s, from the start of the move to the splash
  const double fallTime = std::sqrt(2 * 0.31 / 9.81);  // s, the strawberry falls 0.31 m

  // Angular velocity and acceleration of the camera, in camera axes.
  const auto rotation = [robot](const Vector& q, const Vector& qd) -> Vector {
    return robot.toolMotion(q, qd, Vector::Zero(q.size())).w;
  };
  const auto spin = [robot](const Vector& q, const Vector& qd, const Vector& qdd) -> Vector {
    return robot.toolMotion(q, qd, qdd).wd;
  };
  const Constraints joints{std::make_shared<JointVelocity>(velocity), std::make_shared<JointAcceleration>(acceleration),
                           std::make_shared<JointJerk>(jerk)};
  Constraints shot = joints;
  shot.push_back(std::make_shared<ToolJerkNorm>(camera.jerk(), cameraJerk));
  shot.push_back(std::make_shared<ToolVelocity>(rotation, Vector::Constant(3, angularSpeed)));
  shot.push_back(std::make_shared<ToolAcceleration>(spin, Vector::Constant(3, angularAcceleration)));
  shot.push_back(std::make_shared<vegam_ext::ImageVelocity>(pinhole, points, pixelSpeed));

  vegam::PlanOptions options;
  options.algorithm = vegam::PlanOptions::Algorithm::TOPPRA3;
  options.gridpoints = toVector(data["positions"]);
  const vegam::PlanResult fastest = planOrThrow(path, shot, options);
  const double fastestHero = fastest.trajectory->timeAtPathPosition(hero);
  options.duration = fastest.trajectory->duration() * std::max(cue, fallTime) / fastestHero;
  const vegam::PlanResult timed = planOrThrow(path, shot, options);
  options.duration = 0;
  const vegam::PlanResult jointsOnly = planOrThrow(path, joints, options);

  std::printf("%-12s %9s %15s %13s %18s %18s\n", "", "time [s]", "hero pose [s]", "drop at [s]", "image speed [px/s]",
              "camera jerk [m/s3]");
  for (const auto& [name, result] : {std::pair<const char*, const vegam::PlanResult&>{"timed", timed},
                                     {"fastest", fastest}, {"joints only", jointsOnly}}) {
    const vegam::Parameterizer& trajectory = *result.trajectory;
    const Samples s = sample(trajectory, 0.004);
    double image = 0, peakJerk = 0;
    for (std::size_t i = 0; i < s.size(); ++i) {
      image = std::max(image, pinhole->maxPixelSpeed(s.q[i], s.qd[i], points));
      peakJerk = std::max(peakJerk, camera.world(s.q[i], s.qd[i], s.qdd[i], s.qddd[i]).j.norm());
    }
    const double atHero = trajectory.timeAtPathPosition(hero);
    std::printf("%-12s %9.3f %15.3f %13.3f %18.1f %18.1f\n", name, trajectory.duration(), atHero, atHero - fallTime,
                image, peakJerk);
  }
  std::printf("\nThe strawberry falls for %.3f s: it is dropped that long before the camera reaches the hero pose.\n",
              fallTime);
  return 0;
}
