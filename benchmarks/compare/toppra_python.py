"""Time TOPPRA Python on the waypoint problems written by `compare waypoints --problems-out`.

Each problem gets a clamped cubic spline at uniform path positions on [0, 1], joint velocity
and acceleration limits, the seidel solver and TOPPRA's default grid and output spline,
the same inputs as the C++ runs. Rows match the CSV columns of the C++ binary.
"""

import argparse
import csv
import sys
import time
import warnings
from collections import defaultdict

import numpy as np

warnings.filterwarnings("ignore", category=SyntaxWarning)
import toppra  # noqa: E402
import toppra.constraint as tc  # noqa: E402

toppra.setup_logging("ERROR")


def load(path):
    problems = defaultdict(lambda: {"q": []})
    with open(path) as f:
        for row in csv.reader(f):
            key = tuple(int(x) for x in row[:3])
            values = np.array(row[4:], dtype=float)
            if row[3] == "q":
                problems[key]["q"].append(values)
            else:
                problems[key][row[3]] = values
    return problems


def solve(poses, v, a):
    path = toppra.SplineInterpolator(np.linspace(0, 1, len(poses)), poses, bc_type="clamped")
    limits = [
        tc.JointVelocityConstraint(np.column_stack([-v, v])),
        tc.JointAccelerationConstraint(np.column_stack([-a, a])),
    ]
    solver = toppra.algorithm.TOPPRA(limits, path, solver_wrapper="seidel")
    return solver, solver.compute_trajectory()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("problems")
    parser.add_argument("--warmups", type=int, default=5)
    args = parser.parse_args()
    problems = load(args.problems)
    first = next(iter(problems.values()))
    for _ in range(args.warmups):
        solve(np.array(first["q"]), first["v"], first["a"])

    out = csv.writer(sys.stdout, lineterminator="\n")
    out.writerow(
        [
            "study",
            "dof",
            "waypoints",
            "problem",
            "method",
            "ok",
            "compute_us",
            "duration_s",
            "peak_velocity",
            "peak_acceleration",
            "peak_jerk",
            "final_error",
            "gridpoints",
        ]
    )
    for (dof, count, index), p in problems.items():
        poses = np.array(p["q"])
        start = time.perf_counter()
        solver, trajectory = solve(poses, p["v"], p["a"])
        elapsed = (time.perf_counter() - start) * 1e6
        if trajectory is None:
            out.writerow(["waypoints", dof, count, index, "TOPPRA Python", 0, elapsed] + [""] * 6)
            continue
        ts = np.linspace(0, trajectory.duration, 2001)
        peak_v = np.max(np.abs(trajectory(ts, 1)) / p["v"])
        peak_a = np.max(np.abs(trajectory(ts, 2)) / p["a"])
        error = np.max(np.abs(trajectory(ts[-1]) - poses[-1]))
        out.writerow(
            [
                "waypoints",
                dof,
                count,
                index,
                "TOPPRA Python",
                1,
                f"{elapsed:.3f}",
                f"{trajectory.duration:.10g}",
                f"{peak_v:.10g}",
                f"{peak_a:.10g}",
                0,
                f"{error:.3g}",
                len(solver.problem_data.gridpoints),
            ]
        )


if __name__ == "__main__":
    main()
