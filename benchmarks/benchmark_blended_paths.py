"""Benchmark TOPPRA3 on blended waypoint paths.

python benchmarks/benchmark_blended_paths.py
"""

import argparse
import statistics
import time

import numpy as np

import vegam as ta
import vegam.algorithm as algo
import vegam.constraint as constraint

DOF = 6
VLIM, ALIM, JLIM = 2.0, 8.0, 80.0
SETS = [(4, 1.5), (8, 1.5), (20, 1.5), (40, 0.3)]  # waypoints, amplitude
TOLERANCES = [1e-4, 1e-3, 0.01, 0.05, 0.2, np.inf]
DEVIATIONS = [0.05, 0.2]


def constraints(jerk=True):
    cs = [
        constraint.JointVelocity(np.full(DOF, VLIM)),
        constraint.JointAcceleration(np.full(DOF, ALIM)),
    ]
    if jerk:
        cs.append(constraint.JointJerk(np.full(DOF, JLIM)))
    return cs


def line_positions(waypoints):
    return np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(waypoints, axis=0), axis=1))])


def lines(waypoints):
    """The piecewise linear path through the waypoints, parametrized by
    the length along the lines (as BlendedPath)."""
    ss = line_positions(waypoints)
    coefficients = [
        np.vstack([(b - a) / (s1 - s0), a])
        for a, b, s0, s1 in zip(waypoints[:-1], waypoints[1:], ss[:-1], ss[1:], strict=False)
    ]
    return ta.PiecewisePolyPath(coefficients, list(ss))


def run(make_instance, reps):
    """Median time [ms] over reps fresh instances, and the last result."""
    times = []
    for _ in range(reps):
        instance = make_instance()
        t0 = time.perf_counter()
        traj = instance.compute_trajectory()
        times.append((time.perf_counter() - t0) * 1e3)
    return statistics.median(times), traj, instance.problem_data


def max_ratio(traj, samples):
    ts = np.linspace(0, traj.duration, samples)
    _, qd, qdd, qddd = traj.eval_derivatives(ts)
    return max(np.max(np.abs(qd)) / VLIM, np.max(np.abs(qdd)) / ALIM, np.max(np.abs(qddd)) / JLIM)


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--paths", type=int, default=6)
    parser.add_argument("--reps", type=int, default=3)
    parser.add_argument("--samples", type=int, default=200001)
    parser.add_argument("--seed", type=int, default=0)
    args = parser.parse_args()

    rows = (
        ["stopping at each waypoint"]
        + [f"blended, {t:g} rad" if np.isfinite(t) else "blended, no bound" for t in TOLERANCES]
        + [f"lines with `path_deviation={d:g}`" for d in DEVIATIONS]
        + ["spline through the waypoints"]
    )
    cells = {row: [] for row in rows}
    worst, slowed, checked, failures = 0.0, 0, 0, 0
    toppra_times, build_times = [], []
    rng = np.random.default_rng(args.seed)
    for nwp, amplitude in SETS:
        results = {row: ([], []) for row in rows}  # durations, times
        for _ in range(args.paths):
            wp = rng.uniform(-amplitude, amplitude, (nwp, DOF))

            def record(row, t, traj):
                if traj is None:
                    results[row][0].append(np.nan)
                else:
                    results[row][0].append(traj.duration)
                results[row][1].append(t)

            # One rest-to-rest trajectory per line.
            total_t, total_d, ok = 0.0, 0.0, True
            for a, b in zip(wp[:-1], wp[1:], strict=False):
                segment = ta.BlendedPath(np.array([a, b]), tolerance=0.01)
                t, traj, _ = run(lambda: algo.TOPPRA3(segment, constraints()), args.reps)
                total_t += t
                ok = ok and traj is not None
                total_d += traj.duration if traj is not None else 0.0
            results[rows[0]][0].append(total_d if ok else np.nan)
            results[rows[0]][1].append(total_t)

            for tol, row in zip(TOLERANCES, rows[1 : 1 + len(TOLERANCES)], strict=False):
                t0 = time.perf_counter()
                path = ta.BlendedPath(wp, tolerance=tol)
                build_times.append((time.perf_counter() - t0) * 1e3)
                t, traj, data = run(lambda: algo.TOPPRA3(path, constraints()), args.reps)
                record(row, t, traj)
                if traj is None:
                    failures += 1
                    continue
                checked += 1
                slowed += data.time_scaling > 1
                worst = max(worst, max_ratio(traj, args.samples))
                t2, _, _ = run(lambda: algo.TOPPRA(path, constraints(jerk=False)), args.reps)
                toppra_times.append(t2)

            if nwp < 40:
                line_path = lines(wp)
                for dev, row in zip(DEVIATIONS, rows[1 + len(TOLERANCES) : -1], strict=False):
                    t, traj, _ = run(lambda: algo.TOPPRA3(line_path, constraints(), path_deviation=dev), args.reps)
                    record(row, t, traj)

            spline = ta.SplineInterpolator(wp, line_positions(wp), bc_type="clamped")
            t, traj, _ = run(lambda: algo.TOPPRA3(spline, constraints()), args.reps)
            record(rows[-1], t, traj)

        for row in rows:
            durations, times = results[row]
            if not durations:
                cells[row].append("")
            elif np.any(np.isnan(durations)):
                cells[row].append(f"{np.sum(np.isnan(durations))} failed")
            else:
                cells[row].append(f"{np.mean(durations):.2f} s, {np.median(times):.0f} ms")

    print("| path | " + " | ".join(f"{n} waypoints" for n, _ in SETS) + " |")
    print("|---|" + "---|" * len(SETS))
    for row in rows:
        print(f"| {row} | " + " | ".join(cells[row]) + " |")
    print(
        f"\nblended trajectories: {checked} checked, {failures} failed, "
        f"largest limit ratio {worst:.6f} on {args.samples} samples, {slowed} slowed down"
    )
    print(f"TOPPRA on the blended paths: {min(toppra_times):.1f} to {max(toppra_times):.1f} ms")
    print(f"building a blended path: {min(build_times):.2f} to {max(build_times):.2f} ms")


if __name__ == "__main__":
    main()
