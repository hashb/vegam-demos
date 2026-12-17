// State-to-state benchmark: the cost of nonzero start and end states in vegam TOPPRA and
// TOPPRA3, and which path makes Ruckig-style states feasible.
//
// Inputs follow Ruckig's benchmark distribution (6 joints, positions ~ N(0, 4), per-joint
// velocity, acceleration and jerk limits ~ U(0.1, 12)). Start and goal velocities and
// accelerations are uniform in +-frac of each joint's limits. For each problem:
//   - vegam::stateToStatePath builds one path, solved with its boundary states ("state")
//     and rest-to-rest on the same path ("rest"), by TOPPRA and by TOPPRA3;
//   - Ruckig Community solves the states directly;
//   - TOPPRA3 retimes the geometric path of Ruckig's trajectory, computed with 2% lower
//     limits so that Ruckig's own timing is strictly feasible on it.
// Compute times are the minimum of `repeats` runs. One CSV row per solve.
//
//   state_to_state [problems=200] [repeats=3] > results.csv
#include <ruckig/ruckig.hpp>
#include <vegam/all.hpp>

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <random>
#include <string>
#include <vector>

using namespace vegam;
using Clock = std::chrono::steady_clock;

struct Problem {
  JointState start, goal;
  Vector v, a, j;
};

Problem makeProblem(int dof, std::mt19937_64& gen, double velFrac, double accFrac) {
  std::normal_distribution<double> position(0.0, 4.0);
  std::uniform_real_distribution<double> limit(0.1, 12.0), unit(-1.0, 1.0);
  Problem p;
  p.start.position = p.goal.position = p.v = p.a = p.j = Vector(dof);
  for (int d = 0; d < dof; ++d) {
    p.start.position[d] = position(gen);
    p.goal.position[d] = position(gen);
    p.v[d] = limit(gen);
    p.a[d] = limit(gen);
    p.j[d] = limit(gen);
  }
  p.start.velocity = p.goal.velocity = p.start.acceleration = p.goal.acceleration =
      Vector::Zero(dof);
  for (int d = 0; d < dof; ++d) {
    p.start.velocity[d] = velFrac * unit(gen) * p.v[d];
    p.goal.velocity[d] = velFrac * unit(gen) * p.v[d];
    p.start.acceleration[d] = accFrac * unit(gen) * p.a[d];
    p.goal.acceleration[d] = accFrac * unit(gen) * p.a[d];
  }
  return p;
}


// The geometric path of Ruckig's own state-to-state trajectory, with s = t: Ruckig's
// timing (sd = 1) is feasible for the joint limits, so vegam can only shorten it.
struct RuckigPath {
  bool ok = false;
  double us = 0, duration = NAN;
  StateToStatePath built;
};

RuckigPath ruckigPath(const Problem& p, double scale = 1.0) {
  constexpr size_t DOFs = 6;
  RuckigPath out;
  ruckig::Ruckig<DOFs> otg;
  ruckig::InputParameter<DOFs> input;
  for (size_t d = 0; d < DOFs; ++d) {
    input.current_position[d] = p.start.position[d];
    input.current_velocity[d] = p.start.velocity[d];
    input.current_acceleration[d] = p.start.acceleration[d];
    input.target_position[d] = p.goal.position[d];
    input.target_velocity[d] = p.goal.velocity[d];
    input.target_acceleration[d] = p.goal.acceleration[d];
    input.max_velocity[d] = scale * p.v[d];
    input.max_acceleration[d] = scale * p.a[d];
    input.max_jerk[d] = scale * p.j[d];
  }
  ruckig::Trajectory<DOFs> traj;
  const auto t0 = Clock::now();
  const auto result = otg.calculate(input, traj);
  out.us = std::chrono::duration<double, std::micro>(Clock::now() - t0).count();
  if (result != ruckig::Result::Working) return out;
  out.duration = traj.get_duration();
  // Knots: every jerk switch of every joint (brake pre-profile, then the 7 phases).
  std::vector<double> knots{0.0, out.duration};
  const auto profiles = traj.get_profiles();
  for (const auto& prof : profiles[0]) {
    knots.push_back(prof.brake.t[0]);
    knots.push_back(prof.brake.duration);
    for (double ts : prof.t_sum) knots.push_back(prof.brake.duration + ts);
  }
  std::sort(knots.begin(), knots.end());
  std::vector<double> s;
  for (double k : knots)
    if (k >= 0 && k <= out.duration && (s.empty() || k > s.back() + 1e-9 * (1 + out.duration)))
      s.push_back(k);
  if (s.back() < out.duration) s.back() = out.duration;
  const size_t segs = s.size() - 1;
  std::vector<double> coeffs(segs * 4 * DOFs);
  std::array<double, DOFs> q, qd, qdd, qddd, q1, qd1, qdd1, qddd1;
  for (size_t i = 0; i < segs; ++i) {
    const double h = s[i + 1] - s[i];
    size_t section;
    traj.at_time(s[i], q, qd, qdd, qddd, section);
    traj.at_time(s[i] + 0.5 * h, q1, qd1, qdd1, qddd1, section);  // the jerk of this piece
    for (size_t d = 0; d < DOFs; ++d) {
      double* c = coeffs.data() + (i * DOFs + d) * 4;
      c[0] = qddd1[d] / 6;
      c[1] = qdd[d] / 2;
      c[2] = qd[d];
      c[3] = q[d];
    }
  }
  out.built.path = std::make_shared<PiecewisePolyPath>(std::move(coeffs), 3, int(DOFs), s);
  auto restAt = [&](const JointState& st) {
    return st.velocity.isZero(0) && st.acceleration.isZero(0);
  };
  out.built.boundary.sd_start = restAt(p.start) ? 0 : 1;
  out.built.boundary.sd_end = restAt(p.goal) ? 0 : 1;
  out.ok = true;
  return out;
}

struct Outcome {
  bool ok = false;
  double us = 0, duration = NAN, stateError = NAN, v = NAN, a = NAN, j = NAN;
  std::string reason;
};

Outcome solve(const StateToStatePath& built, const Problem& p, bool jerk, bool moving,
              int repeats, int intervals = 0) {
  LinearConstraintPtrs limits{std::make_shared<constraint::JointVelocity>(p.v),
                              std::make_shared<constraint::JointAcceleration>(p.a)};
  if (jerk) limits.push_back(std::make_shared<constraint::JointJerk>(p.j));
  PlanOptions options;
  options.algorithm = jerk ? PlanOptions::Algorithm::TOPPRA3 : PlanOptions::Algorithm::TOPPRA;
  if (moving) options.boundary = built.boundary;
  options.intervals = intervals;
  Outcome out;
  PlanResult result;
  out.us = 1e300;
  for (int r = 0; r < repeats; ++r) {
    const auto t0 = Clock::now();
    result = plan(built.path, limits, options);
    const auto t1 = Clock::now();
    out.us = std::min(out.us, std::chrono::duration<double, std::micro>(t1 - t0).count());
  }
  out.ok = result.ok();
  if (!out.ok) {
    out.reason = toString(result.status);
    const std::string& m = result.message;
    if (m.find("too fast to reach") != std::string::npos) out.reason += ":start_too_fast";
    else if (m.find("too slow to reach") != std::string::npos) out.reason += ":start_too_slow";
    else if (m.find("exceeds the velocity limits at the start") != std::string::npos)
      out.reason += ":start_over_limit";
    else if (m.find("end path velocity") != std::string::npos) out.reason += ":end_over_limit";
    else if (m.find("reaches the boundary states") != std::string::npos)
      out.reason += ":jerk_unreachable";
    else if (m.find("controllable set") != std::string::npos) out.reason += ":uncontrollable";
    return out;
  }
  const Parametrizer& t = *result.trajectory;
  out.duration = t.duration();
  const JointState want0 = moving ? p.start : JointState{p.start.position, {}, {}};
  const JointState want1 = moving ? p.goal : JointState{p.goal.position, {}, {}};
  const Eigen::Index dof = p.v.size();
  auto orZero = [&](const Vector& x) { return x.size() ? x : Vector(Vector::Zero(dof)); };
  out.stateError = 0;
  for (int e = 0; e < 2; ++e) {
    const JointState& w = e ? want1 : want0;
    const double time = e ? out.duration : 0.0;
    out.stateError = std::max(out.stateError, (t.evalSingle(time, 0) - w.position).cwiseAbs().maxCoeff());
    out.stateError = std::max(out.stateError, (t.evalSingle(time, 1) - orZero(w.velocity)).cwiseAbs().maxCoeff());
    if (jerk)
      out.stateError = std::max(out.stateError, (t.evalSingle(time, 2) - orZero(w.acceleration)).cwiseAbs().maxCoeff());
  }
  out.v = out.a = out.j = 0;
  const int samples = 2000;
  for (int i = 0; i <= samples; ++i) {
    const double time = out.duration * i / samples;
    out.v = std::max(out.v, t.evalSingle(time, 1).cwiseAbs().cwiseQuotient(p.v).maxCoeff());
    out.a = std::max(out.a, t.evalSingle(time, 2).cwiseAbs().cwiseQuotient(p.a).maxCoeff());
    out.j = std::max(out.j, t.evalSingle(time, 3).cwiseAbs().cwiseQuotient(p.j).maxCoeff());
  }
  return out;
}

int main(int argc, char** argv) {
  const int problems = argc > 1 ? std::atoi(argv[1]) : 200;
  const int repeats = argc > 2 ? std::atoi(argv[2]) : 3;
  const int dof = 6;
  struct Scenario {
    const char* name;
    double vel, acc;
  };
  const std::vector<Scenario> scenarios{{"v0.1", 0.1, 0.0},
                                        {"v0.1_a0.1", 0.1, 0.1},
                                        {"v0.3", 0.3, 0.0},
                                        {"v0.3_a0.3", 0.3, 0.3},
                                        {"v0.5_a0.5", 0.5, 0.5}};
  std::printf("scenario,problem,algorithm,boundary,ok,reason,compute_us,duration,state_error,"
              "v_ratio,a_ratio,j_ratio,sd_start,sdd_start,sd_end,sdd_end\n");
  for (const Scenario& sc : scenarios) {
    std::mt19937_64 gen(20261217);
    for (int i = 0; i < problems; ++i) {
      const Problem p = makeProblem(dof, gen, sc.vel, sc.acc);
      const StateToStatePath built = stateToStatePath(p.start, p.goal);
      for (bool jerk : {false, true})
        for (bool moving : {true, false}) {
          const Outcome o = solve(built, p, jerk, moving, repeats);
          const BoundaryConditions& b = built.boundary;
          std::printf("%s,%d,%s,%s,%d,%s,%.1f,%.6g,%.3g,%.6g,%.6g,%.6g,%.6g,%.6g,%.6g,%.6g\n",
                      sc.name, i, jerk ? "TOPPRA3" : "TOPPRA", moving ? "state" : "rest", o.ok,
                      o.reason.c_str(), o.us, o.duration, o.stateError, o.v, o.a, o.j,
                      b.sd_start, b.sdd_start, b.sd_end, b.sdd_end);
          std::fflush(stdout);
        }
      // Ruckig alone, and TOPPRA3 on Ruckig's path.
      RuckigPath rp = ruckigPath(p);
      for (int r = 1; r < repeats; ++r) rp.us = std::min(rp.us, ruckigPath(p).us);
      std::printf("%s,%d,Ruckig,state,%d,,%.1f,%.6g,0,1,1,1,,,,\n", sc.name, i, rp.ok, rp.us,
                  rp.duration);
      // Ruckig with 2% lower limits gives a path on which its timing is strictly feasible.
      const RuckigPath inner = ruckigPath(p, 0.98);
      if (inner.ok) {
        const Outcome o = solve(inner.built, p, true, true, repeats, 50);
        std::printf("%s,%d,TOPPRA3 on Ruckig path,state,%d,%s,%.1f,%.6g,%.3g,%.6g,%.6g,%.6g,,,,\n",
                    sc.name, i, o.ok, o.reason.c_str(), o.us, o.duration, o.stateError, o.v,
                    o.a, o.j);
      }
      std::fflush(stdout);
    }
  }
}
