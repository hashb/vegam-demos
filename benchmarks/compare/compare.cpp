// Ruckig-style comparison of vegam against Ruckig Community and TOPPRA C++.
//
//   compare state     [--problems N] [--max-dof D]           state-to-state, vegam vs Ruckig
//   compare waypoints [--problems N] [--dofs 3,6,7]
//                     [--counts 2,3,...] [--problems-out F]  waypoints, vegam vs TOPPRA C++
//
// Each run prints one CSV row per method and input. Inputs are generated from fixed seeds, so
// toppra_python.py can rebuild the waypoint problems from --problems-out.
#include <ruckig/ruckig.hpp>
#include <toppra/algorithm/toppra.hpp>
#include <toppra/constraint/linear_joint_acceleration.hpp>
#include <toppra/constraint/linear_joint_velocity.hpp>
#include <toppra/geometric_path/piecewise_poly_path.hpp>
#include <toppra/parametrizer/const_accel.hpp>
#include <vegam/all.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iostream>
#include <memory>
#include <random>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace {
using Clock = std::chrono::steady_clock;
using vegam::Vector;
using vegam::Vectors;

double micros(Clock::time_point a, Clock::time_point b) {
  return std::chrono::duration<double, std::micro>(b - a).count();
}

// Peak |v|, |a|, |j| over the limits on a uniform time grid, plus the final position error.
struct Check {
  double v = 0, a = 0, j = 0, error = 0;
};

template <class Eval>
Check check(double duration, const Vector& goal, const Vector& v, const Vector& a, const Vector& j,
            Eval eval, int samples = 2000) {
  const auto dof = goal.size();
  Check c;
  Vector q(dof), qd(dof), qdd(dof), qddd(dof);
  for (int i = 0; i <= samples; ++i) {
    eval(duration * i / samples, q, qd, qdd, qddd);
    if (!q.allFinite() || !qd.allFinite() || !qdd.allFinite())
      throw std::runtime_error("Non-finite state");
    c.v = std::max(c.v, qd.cwiseAbs().cwiseQuotient(v).maxCoeff());
    c.a = std::max(c.a, qdd.cwiseAbs().cwiseQuotient(a).maxCoeff());
    if (j.size()) c.j = std::max(c.j, qddd.cwiseAbs().cwiseQuotient(j).maxCoeff());
  }
  c.error = (q - goal).cwiseAbs().maxCoeff();
  return c;
}

// vegam evaluates jerk exactly on its piecewise polynomials.
Check checkVegam(const vegam::Parametrizer& t, const Vector& goal, const Vector& v, const Vector& a,
                 const Vector& j) {
  return check(t.duration(), goal, v, a, j,
               [&](double time, Vector& q, Vector& qd, Vector& qdd, Vector& qddd) {
                 q = t.evalSingle(time, 0);
                 qd = t.evalSingle(time, 1);
                 qdd = t.evalSingle(time, 2);
                 qddd = t.evalSingle(time, 3);
               });
}

bool quiet = false;  // Set during warm-up.

void row(const std::string& study, int dof, int count, int problem, const std::string& method,
         bool ok, double compute_us, double duration, const Check& c, long grid = 0) {
  if (quiet) return;
  std::cout << study << ',' << dof << ',' << count << ',' << problem << ',' << method << ',' << ok
            << ',' << compute_us << ',' << duration << ',' << c.v << ',' << c.a << ',' << c.j << ','
            << c.error << ',' << grid << '\n';
}

void failed(const std::string& study, int dof, int count, int problem, const std::string& method,
            double compute_us) {
  row(study, dof, count, problem, method, false, compute_us, NAN, Check{NAN, NAN, NAN, NAN});
}

vegam::LinearConstraintPtrs vegamLimits(const Vector& v, const Vector& a, const Vector& j) {
  vegam::LinearConstraintPtrs limits{std::make_shared<vegam::constraint::JointVelocity>(v),
                                     std::make_shared<vegam::constraint::JointAcceleration>(a)};
  if (j.size()) limits.push_back(std::make_shared<vegam::constraint::JointJerk>(j));
  return limits;
}

// ---------------------------------------------------------------------------------------------
// State-to-state: rest-to-rest between two random poses, the inputs of Ruckig's own benchmark
// (test/benchmark_target.cpp) with zero start and target velocity and acceleration.

struct StateProblem {
  Vector q0, q1, v, a, j;
};

StateProblem stateProblem(int dof, std::mt19937_64& gen) {
  std::normal_distribution<double> position(0.0, 4.0);
  std::uniform_real_distribution<double> limit(0.1, 12.0);
  StateProblem p{Vector(dof), Vector(dof), Vector(dof), Vector(dof), Vector(dof)};
  for (int d = 0; d < dof; ++d) {
    p.q0[d] = position(gen);
    p.q1[d] = position(gen);
    p.v[d] = limit(gen);
    p.a[d] = limit(gen);
    p.j[d] = limit(gen);
  }
  return p;
}

template <size_t DOFs>
void ruckigState(const StateProblem& p, int problem, ruckig::Synchronization sync,
                 const char* name) {
  ruckig::Ruckig<DOFs> otg;
  ruckig::InputParameter<DOFs> input;
  for (size_t d = 0; d < DOFs; ++d) {
    input.current_position[d] = p.q0[d];
    input.target_position[d] = p.q1[d];
    input.max_velocity[d] = p.v[d];
    input.max_acceleration[d] = p.a[d];
    input.max_jerk[d] = p.j[d];
  }
  input.synchronization = sync;
  ruckig::Trajectory<DOFs> trajectory;
  const auto t0 = Clock::now();
  const auto result = otg.calculate(input, trajectory);
  const auto t1 = Clock::now();
  if (result != ruckig::Result::Working)
    return failed("state", DOFs, 2, problem, name, micros(t0, t1));
  const double duration = trajectory.get_duration();
  auto c = check(duration, p.q1, p.v, p.a, p.j,
                 [&](double t, Vector& q, Vector& qd, Vector& qdd, Vector& qddd) {
                   std::array<double, DOFs> x, xd, xdd, xddd;
                   size_t section;
                   trajectory.at_time(t, x, xd, xdd, xddd, section);
                   for (size_t d = 0; d < DOFs; ++d) {
                     q[d] = x[d];
                     qd[d] = xd[d];
                     qdd[d] = xdd[d];
                     qddd[d] = xddd[d];
                   }
                 });
  row("state", DOFs, 2, problem, name, true, micros(t0, t1), duration, c);
}

// Time-optimal motion along the straight line q0 + s (q1 - q0): one Ruckig DoF for s in [0, 1]
// with the tightest per-joint limit on each derivative of s.
void ruckigLine(const StateProblem& p, int problem) {
  const int dof = p.q0.size();
  const auto t0 = Clock::now();
  const Vector delta = p.q1 - p.q0, scale = delta.cwiseAbs().cwiseMax(1e-12);
  ruckig::Ruckig<1> otg;
  ruckig::InputParameter<1> input;
  input.current_position = {0};
  input.target_position = {1};
  input.max_velocity = {p.v.cwiseQuotient(scale).minCoeff()};
  input.max_acceleration = {p.a.cwiseQuotient(scale).minCoeff()};
  input.max_jerk = {p.j.cwiseQuotient(scale).minCoeff()};
  ruckig::Trajectory<1> trajectory;
  const auto result = otg.calculate(input, trajectory);
  const auto t1 = Clock::now();
  const char* name = "Ruckig straight line";
  if (result != ruckig::Result::Working)
    return failed("state", dof, 2, problem, name, micros(t0, t1));
  const double duration = trajectory.get_duration();
  auto c = check(duration, p.q1, p.v, p.a, p.j,
                 [&](double t, Vector& q, Vector& qd, Vector& qdd, Vector& qddd) {
                   std::array<double, 1> x, xd, xdd, xddd;
                   size_t section;
                   trajectory.at_time(t, x, xd, xdd, xddd, section);
                   q = p.q0 + x[0] * delta;
                   qd = xd[0] * delta;
                   qdd = xdd[0] * delta;
                   qddd = xddd[0] * delta;
                 });
  row("state", dof, 2, problem, name, true, micros(t0, t1), duration, c);
}

void vegamState(const StateProblem& p, int problem) {
  const auto t0 = Clock::now();
  // The straight line q(s) = q0 + s (q1 - q0), s in [0, 1], as in ruckigLine().
  vegam::Matrix coefficients(2, p.q0.size());
  coefficients.row(0) = (p.q1 - p.q0).transpose();
  coefficients.row(1) = p.q0.transpose();
  auto path = std::make_shared<vegam::PiecewisePolyPath>(vegam::Matrices{coefficients},
                                                         std::vector<double>{0, 1});
  auto result = vegam::plan(path, vegamLimits(p.v, p.a, p.j));
  const auto t1 = Clock::now();
  const int dof = p.q0.size();
  if (!result.ok()) return failed("state", dof, 2, problem, "vegam TOPPRA3", micros(t0, t1));
  row("state", dof, 2, problem, "vegam TOPPRA3", true, micros(t0, t1),
      result.trajectory->duration(), checkVegam(*result.trajectory, p.q1, p.v, p.a, p.j));
}

void vegamWaypointSolver(const std::string& study, const Vectors& poses, const Vector& v,
                         const Vector& a, const Vector& j, int problem) {
  const int dof = v.size(), count = poses.size();
  const auto t0 = Clock::now();
  vegam::algorithm::WaypointResult result;
  try {
    result = vegam::algorithm::WaypointSolver().solve(poses, v, a, j);
  } catch (const std::exception&) {
    return failed(study, dof, count, problem, "vegam WaypointSolver", micros(t0, Clock::now()));
  }
  const auto t1 = Clock::now();
  row(study, dof, count, problem, "vegam WaypointSolver", true, micros(t0, t1),
      result.trajectory->duration(), checkVegam(*result.trajectory, poses.back(), v, a, j));
}

template <size_t DOFs>
void stateForDof(int problems, int max_dof) {
  if constexpr (DOFs > 0) {
    if ((int)DOFs > max_dof) return;
    std::mt19937_64 gen(1000 + DOFs);
    for (int i = 0; i < problems; ++i) {
      const auto p = stateProblem(DOFs, gen);
      ruckigState<DOFs>(p, i, ruckig::Synchronization::Time, "Ruckig");
      ruckigLine(p, i);
      vegamState(p, i);
      vegamWaypointSolver("state", {p.q0, p.q1}, p.v, p.a, p.j, i);
    }
  }
}

template <size_t... Is>
void stateAll(int problems, int max_dof, std::index_sequence<Is...>) {
  (stateForDof<Is + 1>(problems, max_dof), ...);
}

// ---------------------------------------------------------------------------------------------
// Waypoints: a clamped cubic spline through random poses (TOPPRA, TOPPRA3) or the poses alone
// (WaypointSolver). As on Ruckig's page, the jerk limit is high but finite because TOPPRA has
// no jerk constraint.

struct WaypointProblem {
  Vectors poses;
  Vector v, a, j;
};

WaypointProblem waypointProblem(int dof, int count, std::mt19937_64& gen) {
  std::uniform_real_distribution<double> pose(-1.5, 1.5), vel(1, 3), acc(3, 10);
  WaypointProblem p{Vectors(count, Vector(dof)), Vector(dof), Vector(dof), Vector(dof)};
  for (int d = 0; d < dof; ++d) {
    p.v[d] = vel(gen);
    p.a[d] = acc(gen);
    p.j[d] = 1000;
  }
  for (auto& q : p.poses)
    for (int d = 0; d < dof; ++d) q[d] = pose(gen);
  return p;
}

Vector pathPositions(int count) { return Vector::LinSpaced(count, 0, 1); }

// Defaults: vegam proposes its own grid and enforces the limits on the continuous output.
// With `grid`, vegam solves on TOPPRA's gridpoints without enforcement, the same work as TOPPRA.
void vegamSpline(const WaypointProblem& p, int problem, bool jerk, const Vector& grid = {}) {
  const bool enforce = grid.size() == 0;
  const int dof = p.v.size(), count = p.poses.size();
  const std::string name =
      std::string(jerk ? "vegam TOPPRA3" : "vegam TOPPRA") + (enforce ? "" : " (TOPPRA grid)");
  const auto t0 = Clock::now();
  auto path = vegam::PiecewisePolyPath::cubicSpline(p.poses, pathPositions(count),
                                                    vegam::BoundaryCond::Clamped);
  vegam::PlanOptions options;
  options.enforcement.enabled = enforce;
  options.gridpoints = grid;
  auto result = vegam::plan(path, vegamLimits(p.v, p.a, jerk ? p.j : Vector()), options);
  const auto t1 = Clock::now();
  if (!result.ok()) return failed("waypoints", dof, count, problem, name, micros(t0, t1));
  row("waypoints", dof, count, problem, name, true, micros(t0, t1), result.trajectory->duration(),
      checkVegam(*result.trajectory, p.poses.back(), p.v, p.a, jerk ? p.j : Vector()),
      result.data.gridpoints.size());
}

Vector toppraCpp(const WaypointProblem& p, int problem) {
  const int dof = p.v.size(), count = p.poses.size();
  const auto t0 = Clock::now();
  toppra::Vectors poses(p.poses.begin(), p.poses.end());
  toppra::BoundaryCond clamped("clamped");
  auto path = std::make_shared<toppra::PiecewisePolyPath>(
      toppra::PiecewisePolyPath::CubicSpline(poses, pathPositions(count), {clamped, clamped}));
  auto velocity = std::make_shared<toppra::constraint::LinearJointVelocity>(-p.v, p.v);
  auto acceleration = std::make_shared<toppra::constraint::LinearJointAcceleration>(-p.a, p.a);
  acceleration->discretizationType(toppra::DiscretizationType::Interpolation);
  toppra::algorithm::TOPPRA solver({velocity, acceleration}, path);
  const auto code = solver.computePathParametrization(0, 0);
  if (code != toppra::ReturnCode::OK) {
    failed("waypoints", dof, count, problem, "TOPPRA C++", micros(t0, Clock::now()));
    return {};
  }
  const auto& data = solver.getParameterizationData();
  toppra::parametrizer::ConstAccel trajectory(path, data.gridpoints, data.parametrization);
  const auto t1 = Clock::now();
  const auto range = trajectory.pathInterval();
  const double duration = range[1] - range[0];
  auto c = check(duration, p.poses.back(), p.v, p.a, Vector(),
                 [&](double t, Vector& q, Vector& qd, Vector& qdd, Vector&) {
                   q = trajectory.eval_single(t, 0);
                   qd = trajectory.eval_single(t, 1);
                   qdd = trajectory.eval_single(t, 2);
                 });
  row("waypoints", dof, count, problem, "TOPPRA C++", trajectory.validate(), micros(t0, t1),
      duration, c, data.gridpoints.size());
  return data.gridpoints;
}

std::vector<int> parseList(const std::string& s) {
  std::vector<int> out;
  std::stringstream ss(s);
  for (std::string item; std::getline(ss, item, ',');) out.push_back(std::stoi(item));
  return out;
}

void writeProblem(std::ostream& os, int dof, int count, int problem, const WaypointProblem& p) {
  auto line = [&](const char* kind, const Vector& x) {
    os << dof << ',' << count << ',' << problem << ',' << kind;
    for (double value : x) os << ',' << value;
    os << '\n';
  };
  line("v", p.v);
  line("a", p.a);
  for (const auto& q : p.poses) line("q", q);
}
}  // namespace

int main(int argc, char** argv) {
  if (argc < 2) {
    std::cerr << "Usage: compare state|waypoints [options]\n";
    return 2;
  }
  const std::string mode = argv[1];
  int problems = mode == "state" ? 1000 : 50, max_dof = 7;
  std::vector<int> dofs{6}, counts{2, 3, 4, 6, 8, 12, 16, 24, 32};
  std::string problems_out;
  for (int i = 2; i + 1 < argc; i += 2) {
    const std::string key = argv[i], value = argv[i + 1];
    if (key == "--problems")
      problems = std::stoi(value);
    else if (key == "--max-dof")
      max_dof = std::stoi(value);
    else if (key == "--dofs")
      dofs = parseList(value);
    else if (key == "--counts")
      counts = parseList(value);
    else if (key == "--problems-out")
      problems_out = value;
    else {
      std::cerr << "Unknown option " << key << '\n';
      return 2;
    }
  }
  std::cout.precision(10);
  std::cout << "study,dof,waypoints,problem,method,ok,compute_us,duration_s,peak_velocity,"
               "peak_acceleration,peak_jerk,final_error,gridpoints\n";

  if (mode == "state") {
    // Warm up caches and allocators outside the recorded rows.
    quiet = true;
    std::mt19937_64 warm(1);
    auto p = stateProblem(6, warm);
    for (int i = 0; i < 20; ++i)
      vegam::plan(
          std::make_shared<vegam::PiecewisePolyPath>(
              vegam::Matrices{
                  (vegam::Matrix(2, 6) << (p.q1 - p.q0).transpose(), p.q0.transpose()).finished()},
              std::vector<double>{0, 1}),
          vegamLimits(p.v, p.a, p.j));
    for (int i = 0; i < 1000; ++i)
      ruckigState<6>(stateProblem(6, warm), i, ruckig::Synchronization::Time, "warm-up");
    quiet = false;
    stateAll(problems, max_dof, std::make_index_sequence<7>{});
  } else if (mode == "waypoints") {
    std::ofstream out;
    if (!problems_out.empty()) out.open(problems_out);
    for (int dof : dofs)
      for (int count : counts) {
        std::mt19937_64 gen(100000 + 100 * dof + count);
        for (int i = 0; i < problems; ++i) {
          const auto p = waypointProblem(dof, count, gen);
          if (out.is_open()) writeProblem(out, dof, count, i, p);
          const Vector grid = toppraCpp(p, i);
          if (grid.size()) vegamSpline(p, i, false, grid);
          vegamSpline(p, i, false);
          vegamSpline(p, i, true);
          vegamWaypointSolver("waypoints", p.poses, p.v, p.a, p.j, i);
        }
      }
  } else {
    std::cerr << "Unknown mode " << mode << '\n';
    return 2;
  }
  return 0;
}
