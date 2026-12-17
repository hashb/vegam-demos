#include "timing.hpp"
#include <iomanip>
#include <cstdlib>
#include <type_traits>

using namespace vegam;

template <class Solver>
void run(const Vectors& points, int intervals, int seed, int rep, const char* method,
         bool enforce) {
  bench::Timer timer;
  auto path = PiecewisePolyPath::cubicSpline(points, Vector::LinSpaced(points.size(), 0, 1),
                                             BoundaryCond::Clamped);
  LinearConstraintPtrs constraints{
      std::make_shared<constraint::JointVelocity>(Vector::Constant(6, 2.0)),
      std::make_shared<constraint::JointAcceleration>(Vector::Constant(6, 5.0))};
  if constexpr (std::is_same_v<Solver, algorithm::TOPPRA3>)
    constraints.push_back(std::make_shared<constraint::JointJerk>(Vector::Constant(6, 30.0)));
  Solver solver(path, constraints);
  solver.setIntervals(intervals);
  if (!enforce) {
    LimitEnforcementOptions options;
    options.max_iterations = 0;
    solver.setLimitEnforcement(options);
  }
  timer.ready = bench::Clock::now();
  if (solver.computePathParameterization() != ReturnCode::OK)
    throw std::runtime_error("Solver failed");
  auto trajectory = solver.makeParameterizer();
  timer.sample(*trajectory, 6);
  if (rep >= 0) {
    auto times = trajectory->cycleTimes(0.002);
    Matrix acc(6, times.size()), vel(6, times.size());
    trajectory->evalColumns(times, 1, vel);
    trajectory->evalColumns(times, 2, acc);
    timer.write(std::to_string(intervals + 1), method, seed, rep, trajectory->duration());
    const double v = vel.cwiseAbs().maxCoeff() / 2.0, a = acc.cwiseAbs().maxCoeff() / 5.0;
    std::cout << ',' << v << ',' << a << ',' << (std::max(v, a) <= 1.01) << '\n';
  }
}

int main(int argc, char** argv) {
  const int reps = argc > 1 ? std::stoi(argv[1]) : 3, warmups = argc > 2 ? std::stoi(argv[2]) : 1;
  if (argc > 3 || reps < 1 || warmups < 0) return 2;
  std::cout << std::setprecision(12);
  bench::header(",v_ratio,a_ratio,success");
  for (int n : {50, 100, 200, 400}) {
    for (int seed = 1; seed <= 5; ++seed) {
      std::srand(seed);
      Vectors points;
      for (int i = 0; i < 6; ++i) points.push_back(Vector::Random(6));
      for (int rep = -warmups; rep < reps; ++rep) {
        run<algorithm::TOPPRA>(points, n, seed, rep, "TOPPRA", false);
        run<algorithm::TOPPRA3>(points, n, seed, rep, "TOPPRA3", false);
        run<algorithm::TOPPRA3>(points, n, seed, rep, "TOPPRA3 + enforcement", true);
      }
    }
  }
}
