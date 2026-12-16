// Timing of TOPPRA and TOPPRA3 on random 6-dof paths. Usage: vegam_benchmark [repetitions]
#include <charconv>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <string_view>
#include <vegam/all.hpp>

using namespace vegam;

namespace {

GeometricPathPtr randomPath(int dof, int nwp, unsigned seed) {
  srand(seed);
  Vectors w;
  for (int i = 0; i < nwp; ++i) w.push_back(Vector::Random(dof));
  return PiecewisePolyPath::cubicSpline(w, Vector::LinSpaced(nwp, 0, 1), BoundaryCond::Clamped);
}

template <class F>
double millis(F&& f, int reps) {
  const auto t0 = std::chrono::steady_clock::now();
  for (int r = 0; r < reps; ++r) f();
  return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count() /
         reps;
}

}  // namespace

int main(int argc, char** argv) {
  int reps = 5;
  if (argc > 1) {
    const std::string_view arg(argv[1]);
    if (argc == 2 && (arg == "--help" || arg == "-h")) {
      std::puts("Usage: vegam_benchmark [positive repetition count]");
      return 0;
    }
    const auto end = arg.data() + arg.size();
    const auto parsed = std::from_chars(arg.data(), end, reps);
    if (argc != 2 || parsed.ec != std::errc{} || parsed.ptr != end || reps <= 0) {
      std::fputs("Expected one positive integer repetition count. See --help.\n", stderr);
      return 2;
    }
  }
  const int dof = 6;
  const Vector vlim = Vector::Constant(dof, 2.0), alim = Vector::Constant(dof, 5.0),
               jlim = Vector::Constant(dof, 30.0);
  std::printf("%5s %12s %14s %18s %10s %10s\n", "N", "TOPPRA [ms]", "TOPPRA3 [ms]",
              "TOPPRA3+LE [ms]", "T2 [s]", "T3 [s]");
  for (int N : {50, 100, 200, 400}) {
    double t2 = 0, t3 = 0, t3e = 0, d2 = 0, d3 = 0;
    const int npaths = 5;
    for (unsigned seed = 1; seed <= npaths; ++seed) {
      const GeometricPathPtr path = randomPath(dof, 6, seed);
      LinearConstraintPtrs c{std::make_shared<constraint::JointVelocity>(-vlim, vlim),
                             std::make_shared<constraint::JointAcceleration>(-alim, alim)};
      // One solve of each discretized problem, without the limit
      // enforcement, to time the solvers themselves.
      LimitEnforcementOptions unchecked;
      unchecked.max_iterations = 0;
      algorithm::TOPPRA toppra(path, c);
      toppra.setIntervals(N);
      toppra.setLimitEnforcement(unchecked);
      t2 += millis([&] { toppra.computePathParametrization(); }, reps);
      d2 += toppra.makeParametrizer()->duration();

      c.push_back(std::make_shared<constraint::JointJerk>(jlim));
      algorithm::TOPPRA3 noenf(path, c);
      noenf.setIntervals(N);
      noenf.setLimitEnforcement(unchecked);
      t3 += millis([&] { noenf.computePathParametrization(); }, reps);

      algorithm::TOPPRA3 algo(path, c);
      algo.setIntervals(N);
      t3e += millis([&] { algo.computePathParametrization(); }, reps);
      d3 += algo.makeParametrizer()->duration();
    }
    std::printf("%5d %12.3f %14.2f %18.2f %10.3f %10.3f\n", N, t2 / npaths, t3 / npaths,
                t3e / npaths, d2 / npaths, d3 / npaths);
  }
  return 0;
}
