// Fly-by inspection: a UR5 with a camera tours eleven views of a circuit
// board and takes an image at each without stopping. Motion blur is the
// distance a point travels across the sensor during the exposure, so a
// budget of 1 px at 300 us is a pixel speed limit of 3333 px/s.
//
// Three ways to time the same tour (a cubic spline through the joint
// samples):
//
// - image: ImageVelocity (a constraint written for the demos, in
//   ../../ext/image_velocity.hpp) bounds the pixel speed of board points
//   across the image near each capture, whatever mix of camera motion and
//   rotation causes it.
// - tool: vegam's ToolVelocityNorm near each capture, at the camera speed
//   that gives the blur budget for a flat target straight ahead. It ignores
//   the camera's rotation and the depth of the scene.
// - stop: stop and go, rest to rest between the views, with a wait for the
//   vibration to settle at each capture.
//
// All three keep the camera acceleration under 6 m/s^2 (ToolAccelerationNorm).
#include "common.hpp"
#include "image_velocity.hpp"

using namespace examples;
using namespace vegam::constraint;

const Vector velocity = (Vector(6) << 3.15, 3.15, 3.15, 3.2, 3.2, 3.2).finished();
const Vector acceleration = (Vector(6) << 12, 12, 14, 20, 20, 20).finished();
const Vector jerk = (Vector(6) << 120, 120, 140, 200, 200, 200).finished();
const double cameraAcceleration = 6;  // m/s^2
const double exposure = 300e-6;       // s
const double blur = 1;                // px, allowed motion blur
const double window = 0.015;          // m of camera path before and after each capture
const double edge = 0.002;            // m, the limits start this far before each window and end this far after it
const double settle = 0.15;           // s, stop and go: wait after stopping before the image
const double OFF = 1e3;               // the factor that switches a limit off

struct Capture {
  double s, standoff;
  std::vector<Vec3> points;  // board points in the image, world frame
};

// A gridpoint every third waypoint; with captures, 8 intervals across each
// capture window and one at the capture itself (the pixel speed limit is
// exact at gridpoints).
Vector gridOf(const Vector& positions, const std::vector<Capture>& captures) {
  const double end = positions[positions.size() - 1];
  std::vector<double> g;
  for (Eigen::Index i = 0; i < positions.size(); i += 3) g.push_back(positions[i]);
  for (const Capture& c : captures) {
    const double a = std::max(0.0, c.s - window), b = std::min(end, c.s + window);
    for (int k = 0; k <= 8; ++k) g.push_back(a + (b - a) * k / 8);
    g.insert(g.end(), {a - edge, b + edge, a - 2 * edge, b + 2 * edge, c.s});
  }
  std::sort(g.begin(), g.end());
  std::vector<double> out{0};
  for (const double x : g) {
    if (x <= 0 || x >= end) continue;
    const bool isCapture = std::any_of(captures.begin(), captures.end(), [x](const Capture& c) { return c.s == x; });
    if (x > out.back() + 1e-4) out.push_back(x);
    else if (isCapture) out.back() = x;  // keep the capture, drop the point just before it
  }
  out.push_back(end);
  return Eigen::Map<const Vector>(out.data(), static_cast<Eigen::Index>(out.size()));
}

int main() {
  const json data = loadData("inspection");
  const RobotModel robot = robotFromChain(data["robot"]);  // base to the camera: z along the optical axis
  const ToolPoint camera(robot);
  const json& in = data["intrinsics"];
  const auto pinhole = std::make_shared<vegam_ext::PinholeCamera>(robot, in["fx"], in["fy"], in["cx"], in["cy"]);
  const Vectors waypoints = toVectors(data["waypoints"]);
  const Vector positions = toVector(data["positions"]);  // camera path, plus 0.1 m per rad of joint motion
  const double end = positions[positions.size() - 1];
  std::vector<Capture> captures;
  for (const json& c : data["captures"]) {
    Capture capture{c["s"], c["standoff"], {}};
    for (const json& p : c["points"]) capture.points.push_back(toVec3(p));
    captures.push_back(capture);
  }
  const double pixelSpeed = blur / exposure;  // px/s

  vegam::PlanOptions options;
  options.algorithm = vegam::PlanOptions::Algorithm::TOPPRA3;
  const auto jointAndCamera = [&]() {
    return Constraints{std::make_shared<JointVelocity>(velocity), std::make_shared<JointAcceleration>(acceleration),
                       std::make_shared<JointJerk>(jerk),
                       std::make_shared<ToolAccelerationNorm>(camera.acceleration(), cameraAcceleration)};
  };

  std::printf("%-6s %9s %17s %30s\n", "", "time [s]", "worst blur [px]", "camera speed at captures [m/s]");
  for (const std::string mode : {"image", "tool"}) {
    Constraints limits = jointAndCamera();
    std::vector<Zone> speedCaps;
    for (const Capture& c : captures) {
      const double a = std::max(0.0, c.s - window) - edge, b = std::min(end, c.s + window) + edge;
      if (mode == "image")
        limits.push_back(std::make_shared<vegam_ext::ImageVelocity>(pinhole, c.points, pixelSpeed,
                                                                    zoneScale({{a, b, 1}}, 0, end, OFF)));
      else  // the camera speed at which a flat target at the standoff moves at the pixel speed
        speedCaps.push_back({a, b, pixelSpeed * c.standoff / pinhole->fx()});
    }
    if (mode == "tool")
      limits.push_back(
          std::make_shared<ToolVelocityNorm>(camera.velocity(), scaledLimit(1.0, zoneScale(speedCaps, 0, end, OFF))));
    const auto path = vegam::PiecewisePolyPath::cubicSpline(waypoints, positions, {"not-a-knot", "not-a-knot"});
    options.gridpoints = gridOf(positions, captures);
    const vegam::PlanResult result = planOrThrow(path, limits, options);
    const vegam::Parameterizer& trajectory = *result.trajectory;

    // Blur and camera speed at the moment of each capture.
    double worstBlur = 0, slowest = 1e9, fastest = 0;
    for (const Capture& c : captures) {
      const double t = trajectory.timeAtPathPosition(c.s);
      const Vector q = trajectory.evalSingle(t, 0), qd = trajectory.evalSingle(t, 1);
      worstBlur = std::max(worstBlur, pinhole->maxPixelSpeed(q, qd, c.points) * exposure);
      const double speed = camera.velocity()(q, qd).norm();
      slowest = std::min(slowest, speed);
      fastest = std::max(fastest, speed);
    }
    std::printf("%-6s %9.3f %17.3f %22.3f..%.3f\n", mode.c_str(), trajectory.duration(), worstBlur, slowest, fastest);
  }

  // Stop and go: one rest-to-rest plan between each pair of views.
  std::vector<Eigen::Index> views{0};
  for (const Capture& c : captures)
    views.push_back(std::find(positions.data(), positions.data() + positions.size(), c.s) - positions.data());
  views.push_back(positions.size() - 1);
  double total = static_cast<double>(captures.size()) * (settle + exposure);
  for (std::size_t k = 0; k + 1 < views.size(); ++k) {
    const Eigen::Index i0 = views[k], n = views[k + 1] - views[k] + 1;
    const Vectors part(waypoints.begin() + i0, waypoints.begin() + i0 + n);
    const Vector s = positions.segment(i0, n).array() - positions[i0];
    options.gridpoints = gridOf(s, {});
    total += planOrThrow(vegam::PiecewisePolyPath::cubicSpline(part, s, {"not-a-knot", "not-a-knot"}), jointAndCamera(),
                         options)
                 .trajectory->duration();
  }
  std::printf("%-6s %9.3f %17.3f %22.3f..%.3f\n", "stop", total, 0.0, 0.0, 0.0);
  return 0;
}
