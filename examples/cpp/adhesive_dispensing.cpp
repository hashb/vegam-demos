// Adhesive dispensing: a KUKA KR 210 lays a bead of urethane around the edge
// of a windshield. The pump delivers a constant flow sized for a nozzle speed
// of 300 mm/s, so the bead is even only where the nozzle moves at that speed:
// slower and the bead swells, faster and it thins.
//
// The path is a cubic spline through the joint waypoints of the bead, at their
// arc length along it. Two ways to time it:
//
// - tool limits: the nozzle speed is capped at the bead speed
//   (ToolVelocityNorm) with limits on its acceleration and jerk, on top of the
//   joint limits. TOPPRA3 then holds the nozzle at 300 mm/s everywhere the
//   joints allow.
// - joints only: joint limits alone, then slowed down uniformly (a speed
//   override) to the same cycle time, so both dispense the same volume.
//
// The bead is measured in 5 mm pieces: the volume dispensed while the nozzle
// crosses each piece, relative to an ideal bead. "even bead" is the share of
// pieces within 10 % of it.
#include "common.hpp"

using namespace examples;
using namespace vegam::constraint;

namespace {

constexpr double PI = 3.14159265358979323846;
constexpr double BEAD_SPEED = 0.3;  // m/s, the nozzle speed the pump flow is sized for

struct Run {
  double planned = 0;  // time optimal duration [s]
  Vector t, s;         // time [s] and length of bead laid [m] every 4 ms
  double peakSpeed = 0, maxTilt = 0;
};

// Fraction of 5 mm pieces of bead whose volume is within 10 % of the ideal
// bead, with the run slowed down to `duration` seconds.
double evenBead(const Run& run, double duration) {
  const double stretch = duration / run.planned, length = run.s[run.s.size() - 1];
  const auto n = static_cast<int>(std::ceil(length / 0.005));
  int good = 0;
  double previous = 0;
  Eigen::Index j = 1;
  for (int i = 1; i <= n; ++i) {
    // Time at which the nozzle has laid i pieces: interpolate t(s).
    const double s = length * i / n;
    while (j < run.s.size() - 1 && run.s[j] < s) ++j;
    const double f = (s - run.s[j - 1]) / (run.s[j] - run.s[j - 1]);
    const double t = stretch * (run.t[j - 1] + f * (run.t[j] - run.t[j - 1]));
    // Volume relative to the ideal bead: time spent on the piece over the time at the bead speed.
    const double ratio = BEAD_SPEED * (t - previous) / (length / n);
    good += std::abs(ratio - 1) <= 0.10;
    previous = t;
  }
  return static_cast<double>(good) / n;
}

}  // namespace

int main() {
  const json data = loadData("adhesive_dispensing");
  const RobotModel robot = robotFromChain(data["robot"]);  // base to the nozzle tip, x along the nozzle
  const ToolPoint nozzle(robot);
  // The bead is laid where the nozzle axis meets the glass, `nozzle_gap` beyond the tip.
  const double gap = data["nozzle_gap"];
  json contactChain = data["robot"];
  contactChain.push_back({{"type", "fixed"}, {"xyz", {gap, 0, 0}}});
  const RobotModel contact = robotFromChain(contactChain);

  const Vectors waypoints = toVectors(data["waypoints"]);
  const auto path =
      vegam::PiecewisePolyPath::cubicSpline(waypoints, toVector(data["positions"]), {"not-a-knot", "not-a-knot"});

  const Vector velocity = (PI / 180) * (Vector(6) << 123, 115, 112, 179, 172, 219).finished();  // KR 210 data sheet
  const Vector acceleration = (Vector(6) << 3, 3, 3.5, 6, 6, 8).finished();
  const Vector jerk = (Vector(6) << 25, 25, 30, 50, 50, 60).finished();

  std::vector<Run> runs;
  for (const bool toolLimits : {true, false}) {
    Constraints limits{std::make_shared<JointVelocity>(velocity), std::make_shared<JointAcceleration>(acceleration),
                       std::make_shared<JointJerk>(jerk)};
    if (toolLimits) {
      limits.push_back(std::make_shared<ToolVelocityNorm>(nozzle.velocity(), BEAD_SPEED));
      limits.push_back(std::make_shared<ToolAccelerationNorm>(nozzle.acceleration(), 1.8));
      limits.push_back(std::make_shared<ToolJerkNorm>(nozzle.jerk(), 18.0));
    }
    vegam::PlanOptions options;
    options.algorithm = vegam::PlanOptions::Algorithm::TOPPRA3;
    options.intervals = static_cast<int>(6 * waypoints.size());
    const vegam::PlanResult result = planOrThrow(path, limits, options);

    // Every 4 ms: bead laid so far, nozzle speed, and tilt of the nozzle from vertical.
    const Samples smp = sample(*result.trajectory, 0.004);
    Run run{result.trajectory->duration(), smp.t, Vector::Zero(smp.t.size())};
    Vec3 previous = contact.toolPose(smp.q[0]).p;
    for (std::size_t i = 0; i < smp.size(); ++i) {
      const auto k = static_cast<Eigen::Index>(i);
      const Vec3 bead = contact.toolPose(smp.q[i]).p;
      const ToolState tip = nozzle.world(smp.q[i], smp.qd[i], smp.qdd[i], smp.qddd[i]);
      if (k) run.s[k] = run.s[k - 1] + (bead - previous).norm();
      previous = bead;
      run.peakSpeed = std::max(run.peakSpeed, tip.v.norm());
      run.maxTilt = std::max(run.maxTilt, std::acos(std::min(1.0, (tip.p.z() - bead.z()) / gap)) * 180 / PI);
    }
    runs.push_back(run);
  }

  const double duration = std::max(runs[0].planned, runs[1].planned);  // both run in the same time
  std::printf("bead length %.3f m, %zu waypoints\n\n", runs[0].s[runs[0].s.size() - 1], waypoints.size());
  std::printf("%-12s %12s %9s %15s %18s %15s\n", "", "planned [s]", "run [s]", "even bead [%]",
              "peak speed [mm/s]", "max tilt [deg]");
  const char* names[] = {"tool limits", "joints only"};
  for (std::size_t i = 0; i < runs.size(); ++i) {
    const Run& r = runs[i];
    std::printf("%-12s %12.3f %9.3f %15.1f %18.1f %15.1f\n", names[i], r.planned, duration,
                100 * evenBead(r, duration), 1000 * r.peakSpeed * r.planned / duration, r.maxTilt);
  }
}
