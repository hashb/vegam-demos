// Local solvers run by default. --cloud sends only the synthetic cases below
// to Ruckig Cloud once per case (requires -DVEGAM_BENCHMARK_RUCKIG=ON).
#include "timing.hpp"

#ifdef VEGAM_BENCHMARK_RUCKIG
#include <ruckig/ruckig.hpp>
#ifndef WITH_CLOUD_CLIENT
#error "Build Ruckig with BUILD_CLOUD_CLIENT enabled for multi-waypoint benchmarks"
#endif
#endif

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <random>
#include <stdexcept>
#include <string>

namespace {
using namespace vegam;
using Clock = std::chrono::steady_clock;
using algorithm::WaypointResult;

struct Case {
  std::string name;
  Vectors poses;
  Vector v, a, j;
};

Case generate(int dof, int count, bool smooth) {
  Case c;
  c.name = std::string(smooth ? "wave" : "random") + "-" + std::to_string(dof) + "x" +
           std::to_string(count);
  std::minstd_rand gen(100 * dof + count);
  c.v = Vector::LinSpaced(dof, 2, 3);
  c.a = Vector::LinSpaced(dof, 6, 10);
  c.j = Vector::LinSpaced(dof, 35, 65);
  for (int i = 0; i < count; ++i) {
    Vector p(dof);
    for (int d = 0; d < dof; ++d)
      p[d] = smooth ? std::sin(0.8 * i + 0.6 * d) * (1 + 0.06 * d)
                    : 2. * (gen() - gen.min()) / (gen.max() - gen.min()) - 1;
    c.poses.push_back(p);
  }
  return c;
}

WaypointResult retime(const Case& c, bench::Timer& timer) {
  auto path = PiecewisePolyPath::cubicSpline(c.poses, Vector::LinSpaced(c.poses.size(), 0, 1),
                                             {BoundaryCond::Clamped, BoundaryCond::Clamped});
  LinearConstraintPtrs limits{std::make_shared<constraint::JointVelocity>(c.v),
                              std::make_shared<constraint::JointAcceleration>(c.a),
                              std::make_shared<constraint::JointJerk>(c.j)};
  timer.ready = Clock::now();
  auto result = plan(path, limits);
  if (!result.ok()) throw std::runtime_error(result.data.message);
  return {result.trajectory, result.trajectory->timesAtPathPositions(path->waypointPositions())};
}

template <class Evaluate>
void report(const Case& c, const char* name, const bench::Timer& timer, int rep,
            const Vector& times, Evaluate eval) {
  if (times.size() != static_cast<Eigen::Index>(c.poses.size()) || !times.allFinite() ||
      times[0] != 0 ||
      (times.tail(times.size() - 1) - times.head(times.size() - 1)).minCoeff() <= 0)
    throw std::runtime_error("Invalid waypoint times.");
  double duration = times[times.size() - 1];
  double error = 0, tv = 0, peak_v = 0, peak_a = 0, peak_j = 0;
  const auto size = c.v.size();
  Vector q(size), v(size), a(size), j(size), prev = Vector::Zero(size);
  auto sample = [&](double t) {
    eval(t, q, v, a, j);
    if (!q.allFinite() || !v.allFinite() || !a.allFinite() || !j.allFinite())
      throw std::runtime_error("Non-finite state.");
  };
  for (Eigen::Index i = 0; i < times.size(); ++i) {
    sample(times[i]);
    error = std::max(error, (q - c.poses[i]).cwiseAbs().maxCoeff());
    if ((i == 0 || i == times.size() - 1) && std::max(v.norm(), a.norm()) > 1e-6)
      throw std::runtime_error("Boundary is not at rest.");
  }
  // Use the same temporal resolution, including transitions to/from zero
  // jerk outside the move, regardless of the solver's internal knot placement.
  constexpr int samples = 20000;
  for (int i = 0; i <= samples; ++i) {
    sample(duration * (double(i) / samples));
    peak_v = std::max(peak_v, v.cwiseQuotient(c.v).cwiseAbs().maxCoeff());
    peak_a = std::max(peak_a, a.cwiseQuotient(c.a).cwiseAbs().maxCoeff());
    peak_j = std::max(peak_j, j.cwiseQuotient(c.j).cwiseAbs().maxCoeff());
    tv += (j - prev).cwiseQuotient(c.j).cwiseAbs().sum();
    prev = j;
  }
  tv += prev.cwiseQuotient(c.j).cwiseAbs().sum();
  if (error > 1e-6 || std::max({peak_v, peak_a, peak_j}) > 1.0002)
    throw std::runtime_error("Waypoint error or sampled limit violation.");
  timer.write(c.name, name, 0, rep, duration);
  std::cout << ',' << tv << ',' << error << ',' << peak_v << ',' << peak_a << ',' << peak_j
            << std::endl;
}

template <class Solve>
void local(const Case& c, const char* name, int reps, int warmups, Solve solve) {
  for (int rep = -warmups; rep < reps; ++rep) {
    bench::Timer timer;
    auto result = solve(timer);
    timer.sample(*result.trajectory, c.v.size());
    if (rep >= 0)
      report(c, name, timer, rep, result.waypoint_times,
             [&](double t, Vector& q, Vector& v, Vector& a, Vector& j) {
               result.trajectory->evalDerivativesSingle(t, q, v, a, j);
             });
  }
}

#ifdef VEGAM_BENCHMARK_RUCKIG
void cloud(const Case& c) {
  bench::Timer timer;
  const size_t dof = c.v.size(), mid = c.poses.size() - 2;
  ruckig::RuckigThrow<ruckig::DynamicDOFs> solver(dof, 0.001, mid);
  ruckig::InputParameter<ruckig::DynamicDOFs> input(dof, mid);
  ruckig::Trajectory<ruckig::DynamicDOFs> traj(dof, mid);
  auto vec = [](const Vector& v) { return std::vector<double>(v.data(), v.data() + v.size()); };
  input.current_position = vec(c.poses.front());
  input.target_position = vec(c.poses.back());
  input.max_velocity = vec(c.v);
  input.max_acceleration = vec(c.a);
  input.max_jerk = vec(c.j);
  for (size_t i = 1; i <= mid; ++i) input.intermediate_positions.push_back(vec(c.poses[i]));
  {
    // The cloud client logs to stdout. Keep the CSV stream machine-readable.
    struct Redirect {
      std::streambuf* saved = std::cout.rdbuf(std::cerr.rdbuf());
      ~Redirect() { std::cout.rdbuf(saved); }
    } redirect;
    timer.ready = Clock::now();
    if (solver.calculate(input, traj) != ruckig::Result::Working)
      throw std::runtime_error("Ruckig solve failed.");
    timer.solved = Clock::now();
  }
  for (int i = 0;; ++i) {
    double t = std::min(i * 0.002, traj.get_duration());
    std::vector<double> state(dof);
    traj.at_time(t, state);
    ++timer.samples;
    if (t >= traj.get_duration()) break;
  }
  timer.end = Clock::now();
  auto arrivals = traj.get_intermediate_durations();
  if (arrivals.size() != mid + 1 || arrivals.back() != traj.get_duration())
    throw std::runtime_error("Missing Ruckig arrivals.");
  Vector times = Vector::Zero(mid + 2);
  std::copy(arrivals.begin(), arrivals.end(), times.data() + 1);
  std::vector<double> p(dof), v(dof), a(dof), j(dof);
  report(c, "RuckigCloud", timer, 0, times,
         [&](double t, Vector& q, Vector& qd, Vector& qdd, Vector& qddd) {
           size_t section;
           traj.at_time(t, p, v, a, j, section);
           q = Eigen::Map<Vector>(p.data(), dof);
           qd = Eigen::Map<Vector>(v.data(), dof);
           qdd = Eigen::Map<Vector>(a.data(), dof);
           qddd = Eigen::Map<Vector>(j.data(), dof);
         });
}
#endif
}  // namespace

int main(int argc, char** argv) {
  const int reps = argc > 1 ? std::stoi(argv[1]) : 3, warmups = argc > 2 ? std::stoi(argv[2]) : 1;
  bool online = argc == 4 && std::string(argv[3]) == "--cloud";
  if (reps < 1 || warmups < 0 || (argc > 3 && !online)) return 2;
#ifndef VEGAM_BENCHMARK_RUCKIG
  if (online) {
    std::cerr << "Configure with -DVEGAM_BENCHMARK_RUCKIG=ON to use --cloud.\n";
    return 2;
  }
#endif
  std::cout << std::setprecision(12);
  bench::header(",jerk_tv,max_pose_error,v_ratio,a_ratio,j_ratio");
  bool failed = false;
  for (auto [dof, count] : {std::pair{2, 4}, {3, 6}, {6, 4}, {6, 8}, {7, 12}}) {
    for (bool smooth : {true, false}) {
      auto c = generate(dof, count, smooth);
      auto run = [&](const char* name, auto fn) {
        try {
          fn();
        } catch (const std::exception& ex) {
          std::cerr << c.name << " " << name << " " << ex.what() << "\n";
          failed = true;
        }
      };
      run("TOPPRA3", [&] {
        local(c, "TOPPRA3", reps, warmups, [&](bench::Timer& timer) { return retime(c, timer); });
      });
      run("WaypointSolver", [&] {
        local(c, "WaypointSolver", reps, warmups, [&](bench::Timer& timer) {
          algorithm::WaypointSolver solver;
          timer.ready = Clock::now();
          return solver.solve(c.poses, c.v, c.a, c.j);
        });
      });
#ifdef VEGAM_BENCHMARK_RUCKIG
      if (online) run("RuckigCloud", [&] { cloud(c); });
#endif
    }
  }
  return failed ? 1 : 0;
}
