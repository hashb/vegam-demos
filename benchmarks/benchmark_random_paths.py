"""Standard TOPPRA3 benchmark over random spline paths.

python benchmarks/benchmark_random_paths.py
python benchmarks/benchmark_random_paths.py --gridpoints-per-segment 5 20 50 auto
python benchmarks/benchmark_random_paths.py --dof 7 --waypoints 8 --problems 100
"""

import argparse
import json
import platform
import sys
import time

import numpy as np

import vegam
import vegam.algorithm
import vegam.constraint


def timed(f, reps):
    best = np.inf
    for _ in range(reps):
        t0 = time.perf_counter()
        result = f()
        best = min(best, time.perf_counter() - t0)
    return best * 1e3, result


def limit_ratios(traj, limits, samples):
    """Largest value/limit ratio of the velocity, acceleration and jerk, sampled densely in time."""
    ts = np.linspace(0, traj.duration, samples)
    _, qd, qdd, qddd = traj.eval_derivatives(ts)
    return {
        name: float(np.max(np.abs(arr) / lim))
        for name, arr, lim in zip(("v_ratio", "a_ratio", "j_ratio"), (qd, qdd, qddd), limits, strict=False)
    }


def random_waypoints(seed, n, dof, distribution, scale):
    rng = np.random.default_rng(seed)
    if distribution == "uniform":
        return scale * rng.uniform(-1.0, 1.0, (n, dof))
    return scale * rng.standard_normal((n, dof))


def make_problem(waypoints, vlim, alim, jlim):
    ss = np.linspace(0, 1, len(waypoints))
    path = vegam.SplineInterpolator(waypoints, ss, bc_type="clamped")
    pcs = [
        vegam.constraint.JointVelocity(vlim),
        vegam.constraint.JointAcceleration(alim),
        vegam.constraint.JointJerk(jlim),
    ]
    return path, pcs


def gridpoints_for(density, segments):
    """``density`` is an int (intervals per spline segment) or ``"auto"``."""
    if density == "auto":
        return None
    return np.linspace(0, 1, int(density) * segments + 1)


def second_order_overshoot(path, pcs, gridpoints, limits, samples):
    """Largest velocity and acceleration ratio of the plain TOPP-RA solution on
    the same grid, without limit enforcement, sampled densely in time."""
    second = vegam.algorithm.TOPPRA(path, pcs[:2], gridpoints=gridpoints)
    second.set_limit_enforcement(max_iterations=0)
    traj = second.compute_trajectory()
    if traj is None:
        return dict(toppra_duration=float("nan"), toppra_v_ratio=float("nan"), toppra_a_ratio=float("nan"))
    ts = np.linspace(0, traj.duration, samples)
    qd, qdd = traj(ts, 1), traj(ts, 2)
    return dict(
        toppra_duration=float(traj.duration),
        toppra_v_ratio=float(np.max(np.abs(qd) / limits[0])),
        toppra_a_ratio=float(np.max(np.abs(qdd) / limits[1])),
    )


def solve_one(pcs, path, gridpoints, limits, reps, samples):
    instance = vegam.algorithm.TOPPRA3(path, pcs, gridpoints=gridpoints)
    time_ms, traj = timed(instance.compute_trajectory, reps)
    pd = instance.problem_data
    row = dict(
        time_ms=float(time_ms),
        N=int(len(pd.gridpoints) - 1),
        return_code=pd.status.name,
        limits_satisfied=bool(pd.limits_satisfied),
        max_limit_ratio=-1.0 if pd.max_limit_ratio is None else float(pd.max_limit_ratio),
        enforcement_iterations=int(pd.enforcement_iterations),
        slp_iterations=int(instance.core.slp_iterations),
    )
    row["success"] = traj is not None and row["return_code"] == "OK" and row["limits_satisfied"]
    if traj is None:
        row.update(duration=float("nan"), v_ratio=float("nan"), a_ratio=float("nan"), j_ratio=float("nan"))
        return row
    row.update(duration=float(traj.duration), **limit_ratios(traj, limits, samples))
    return row


def mean_std(values):
    values = np.asarray([v for v in values if v is not None and np.isfinite(v)], dtype=float)
    if len(values) == 0:
        return float("nan"), float("nan")
    return float(np.mean(values)), float(np.std(values))


def summarize(rows, key):
    return mean_std([r[key] for r in rows])


def fmt_ms(m, s):
    return f"{m:7.1f} +- {s:5.1f}"


def run(args):
    dof = args.dof
    n_wp = args.waypoints
    distribution = args.distribution
    scale = args.scale
    vlim = args.vlim * np.ones(dof)
    alim = args.alim * np.ones(dof)
    jlim = args.jlim * np.ones(dof)
    limits = (vlim, alim, jlim)
    densities = [d if d == "auto" else int(d) for d in args.gridpoints_per_segment]
    segments = n_wp - 1
    seeds = list(range(args.first_seed, args.first_seed + args.problems))

    # The reference duration for T / T_ref is the finest explicit grid of the
    # run (or the only density if there is just one).
    explicit = [d for d in densities if d != "auto"]
    ref_density = max(explicit) if explicit else densities[-1]

    print(
        f"dof={dof}, waypoints={n_wp} ({distribution}, scale {scale:g}), "
        f"{len(seeds)} paths (seeds {seeds[0]}..{seeds[-1]}), limits v={vlim[0]:g} a={alim[0]:g} j={jlim[0]:g}, "
        f"reps={args.reps}, samples={args.samples}"
    )
    print(
        f"gridpoints per segment: {', '.join(str(d) for d in densities)} "
        f"(N = {', '.join(str(d * segments) if d != 'auto' else 'auto' for d in densities)}); "
        f"T_ref from density {ref_density}"
    )
    sys.stdout.flush()

    results = {str(d): [] for d in densities}
    t_start = time.perf_counter()
    for i, seed in enumerate(seeds):
        waypoints = random_waypoints(seed, n_wp, dof, distribution, scale)
        path, pcs = make_problem(waypoints, vlim, alim, jlim)
        for d in densities:
            gridpoints = gridpoints_for(d, segments)
            row = dict(seed=seed, density=d)
            row.update(solve_one(pcs, path, gridpoints, limits, args.reps, args.samples))
            # On the gridpoints TOPPRA3 chooses by default, not on those TOPPRA does.
            second_order_grid = vegam.algorithm.TOPPRA3.propose_gridpoints(path) if gridpoints is None else gridpoints
            row.update(second_order_overshoot(path, pcs, second_order_grid, limits, args.samples))
            results[str(d)].append(row)
        if args.verbose:
            parts = []
            for d in densities:
                r = results[str(d)][-1]
                flag = "" if r["success"] else " FAIL"
                parts.append(
                    f"{d}: {r['time_ms']:.0f} ms T {r['duration']:.2f} v {r['v_ratio']:.3f} "
                    f"2nd-v {r['toppra_v_ratio']:.2f}{flag}"
                )
            print(f"  seed {seed:>3} | " + " | ".join(parts))
            sys.stdout.flush()
        elif (i + 1) % 10 == 0:
            print(f"  {i + 1}/{len(seeds)} paths done ({time.perf_counter() - t_start:.0f} s)")
            sys.stdout.flush()

    # Duration ratio to the reference density on the same path.
    ref_rows = {r["seed"]: r for r in results[str(ref_density)]}
    for d in densities:
        for r in results[str(d)]:
            ref = ref_rows[r["seed"]]["duration"]
            r["duration_ratio"] = float(r["duration"] / ref) if np.isfinite(ref) and ref > 0 else float("nan")

    summary = {}
    print()
    header = (
        f"{'grid/seg':>8} {'N used':>6} | {'time [ms]':>16} | {'T [s]':>16} {'T/T_ref':>14} | "
        f"{'max v/a/j ratio':>19} | {'2nd-order v / a':>15} | {'success':>8}"
    )
    print(header)
    print("-" * len(header))
    flagged = []
    for d in densities:
        rows = results[str(d)]
        s = dict(density=d, problems=len(rows))
        s["N"] = int(np.median([r["N"] for r in rows if r["N"] is not None]))
        s["time_ms"] = summarize(rows, "time_ms")
        s["duration"] = summarize(rows, "duration")
        s["duration_ratio"] = summarize(rows, "duration_ratio")
        for key in ("v_ratio", "a_ratio", "j_ratio", "toppra_v_ratio", "toppra_a_ratio"):
            s[key] = summarize(rows, key)
            s[key + "_max"] = float(np.nanmax([r[key] for r in rows]))
        s["success_rate"] = float(np.mean([r["success"] for r in rows]))
        s["enforcement_iterations"] = summarize(rows, "enforcement_iterations")
        s["slp_iterations"] = summarize(rows, "slp_iterations")
        summary[str(d)] = s
        overshoot = max(s["toppra_v_ratio"][0], s["toppra_a_ratio"][0]) - 1.0
        s["under_resolved"] = bool(overshoot > args.overshoot_warning)
        if s["under_resolved"]:
            flagged.append((d, overshoot))
        print(
            f"{str(d):>8} {s['N']:>6} | {fmt_ms(*s['time_ms'])} | "
            f"{s['duration'][0]:7.3f} +- {s['duration'][1]:5.3f} "
            f"{s['duration_ratio'][0]:6.3f} +- {s['duration_ratio'][1]:5.3f} | "
            f"{s['v_ratio_max']:6.3f} {s['a_ratio_max']:6.3f} {s['j_ratio_max']:6.3f} | "
            f"{s['toppra_v_ratio'][0]:7.3f} {s['toppra_a_ratio'][0]:7.3f} | "
            f"{100 * s['success_rate']:6.0f} %" + ("   <- under-resolved" if s["under_resolved"] else "")
        )
    print(
        "\nN used: gridpoint intervals including the endpoint refinement; time and T: mean +- std over the "
        "paths; T/T_ref: duration relative to the finest grid on the "
        "same path; max v/a/j ratio: worst value/limit of the output over all paths; 2nd-order v / a: mean "
        "overshoot of the unenforced TOPP-RA solution between gridpoints; success: Ok and limits satisfied."
    )
    for d, overshoot in flagged:
        print(
            f"WARNING: {d} gridpoints per segment is too coarse for {n_wp}-waypoint paths: the second-order "
            f"solution overshoots the limits by {100 * overshoot:.0f} % on average between gridpoints "
            f"(threshold {100 * args.overshoot_warning:.0f} %), and the trajectories are "
            f"{100 * (summary[str(d)]['duration_ratio'][0] - 1):.0f} % longer than at density {ref_density}."
        )

    if args.json:
        with open(args.json, "w") as f:
            json.dump(
                dict(
                    args=vars(args),
                    dof=dof,
                    waypoints=n_wp,
                    distribution=distribution,
                    limits=dict(v=float(vlim[0]), a=float(alim[0]), j=float(jlim[0])),
                    platform=platform.platform(),
                    processor=platform.processor(),
                    summary=summary,
                    results=results,
                ),
                f,
                indent=1,
            )
        print(f"\nsaved {args.json}")
    return summary


def main():
    parser = argparse.ArgumentParser(
        description=__doc__.split("\n")[0], formatter_class=argparse.RawDescriptionHelpFormatter, epilog=__doc__
    )
    # Defaults: the vegam_benchmark problems.
    parser.add_argument("--dof", type=int, default=6)
    parser.add_argument("--waypoints", type=int, default=6)
    parser.add_argument(
        "--distribution",
        choices=("uniform", "normal"),
        default="normal",
        help="waypoints uniform in [-scale, scale] or standard normal * scale",
    )
    parser.add_argument("--scale", type=float, default=1.0)
    parser.add_argument("--vlim", type=float, default=2.0)
    parser.add_argument("--alim", type=float, default=5.0)
    parser.add_argument("--jlim", type=float, default=30.0)
    parser.add_argument("--problems", type=int, default=100)
    parser.add_argument("--first-seed", type=int, default=0)
    parser.add_argument(
        "--gridpoints-per-segment",
        nargs="+",
        default=["5", "20", "50"],
        help="gridpoint intervals per spline segment (N = value * (waypoints - 1)); "
        "'auto' uses vegam's gridpoint proposal",
    )
    parser.add_argument("--reps", type=int, default=1, help="timing repetitions (best of)")
    parser.add_argument("--samples", type=int, default=20001, help="time samples for the limit ratios")
    parser.add_argument(
        "--overshoot-warning",
        type=float,
        default=0.10,
        help="flag a grid density whose mean second-order overshoot exceeds this fraction",
    )
    parser.add_argument("--verbose", action="store_true", help="print one line per path")
    parser.add_argument("--json", type=str, default=None)
    args = parser.parse_args()
    for d in args.gridpoints_per_segment:
        if d != "auto" and not d.isdigit():
            parser.error(f"--gridpoints-per-segment: expected positive integers or 'auto', got {d!r}")
    run(args)


if __name__ == "__main__":
    main()
