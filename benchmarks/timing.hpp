#pragma once
#include <chrono>
#include <iostream>
#include <stdexcept>
#include <vegam/all.hpp>

namespace bench {
using Clock = std::chrono::steady_clock;

inline void header(const char* extra = "") {
  std::cout << "case,method,input,rep,preprocessing_ms,solving_ms,postprocessing_ms,compute_ms,"
               "duration_s,samples"
            << extra << '\n';
}

struct Timer {
  Clock::time_point start = Clock::now(), ready, solved, end;
  int samples = 0;

  void sample(const vegam::Parameterizer& trajectory, int dof) {
    solved = Clock::now();
    auto times = trajectory.cycleTimes(0.002);
    vegam::Matrix positions(dof, times.size());
    trajectory.evalColumns(times, 0, positions);
    end = Clock::now();
    samples = times.size();
    if (!positions.allFinite()) throw std::runtime_error("Non-finite position");
  }

  void write(const std::string& group, const char* method, int input, int rep,
             double duration) const {
    using Ms = std::chrono::duration<double, std::milli>;
    std::cout << group << ',' << method << ',' << input << ',' << rep << ','
              << Ms(ready - start).count() << ',' << Ms(solved - ready).count() << ','
              << Ms(end - solved).count() << ',' << Ms(end - start).count() << ',' << duration
              << ',' << samples;
  }
};
}  // namespace bench
