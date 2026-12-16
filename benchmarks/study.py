"""Shared timing and aggregation for the five standalone studies."""

from collections import defaultdict
from time import perf_counter_ns

import numpy as np

from ur5e.workload import sample_times

PHASES = ("preprocessing_ms", "solving_ms", "postprocessing_ms")
METRICS = ("compute_ms", "duration_s", *PHASES, "samples")


def positions(trajectories, ends, times):
    """Use one sampling clock even when a path stops at every waypoint."""
    if len(ends) == 1:
        return trajectories[0](times)
    chunks = []
    start = 0.0
    for traj, end, tick in zip(trajectories, ends, np.split(times, np.searchsorted(times, ends[:-1])), strict=True):
        if len(tick):
            chunks.append(traj(np.clip(tick - start, 0, traj.duration)))
        start = end
    return np.concatenate(chunks)


def measure(args, case, method, key, prepare, check):
    """Each fresh solver has one input path. Run expensive diagnostics outside timing."""
    for rep in range(-args.warmups, args.reps):
        start = perf_counter_ns()
        solvers = prepare()
        ready = perf_counter_ns()
        trajectories = [solver.compute_trajectory() for solver in solvers]
        if any(t is None for t in trajectories):
            if rep >= 0:
                yield dict(case=case, method=method, input=key, rep=rep, success=0, failure="solve")
            continue
        ends = np.cumsum([t.duration for t in trajectories])
        solved = perf_counter_ns()
        times = sample_times(ends[-1])
        samples = positions(trajectories, ends, times)
        finish = perf_counter_ns()
        if rep < 0:
            continue
        if len(samples) != len(times) or not np.isfinite(samples).all():
            raise ValueError(f"Invalid output from {method} for {case} input {key}")
        row = dict(
            case=case,
            method=method,
            input=key,
            rep=rep,
            success=1,
            samples=len(times),
            preprocessing_ms=(ready - start) / 1e6,
            solving_ms=(solved - ready) / 1e6,
            postprocessing_ms=(finish - solved) / 1e6,
            compute_ms=(finish - start) / 1e6,
            duration_s=ends[-1],
        )
        row.update(check(solvers, trajectories))
        yield row


def summarize(trials):
    groups = defaultdict(list)
    for row in trials:
        if row.get("compute_ms") not in (None, ""):
            total = float(row["compute_ms"])
            if not np.isfinite(total) or not np.isclose(total, sum(float(row[k]) for k in PHASES), rtol=1e-8):
                raise ValueError(f"Invalid phase times for {row['case']}")
        groups[row["case"], row["method"]].append(row)
    for (case, method), rows in groups.items():
        complete = [r for r in rows if r.get("compute_ms") not in (None, "")]
        result = dict(
            case=case,
            method=method,
            inputs=len({r["input"] for r in rows}),
            trials=len(rows),
            completed=len(complete),
            success_pct=round(100 * np.mean([int(r.get("success", 1)) for r in rows]), 2),
        )
        if "robot" in rows[0]:
            result["robot"] = rows[0]["robot"]
            result["common_pass_pct"] = round(100 * sum(int(r["common_pass"]) for r in complete) / len(rows), 2)
            result["collision_free_pct"] = round(100 * sum(int(r["collision_free"]) for r in complete) / len(rows), 2)
            result["plan_ms"] = round(float(np.median([float(r["plan_ms"]) for r in rows])), 9)
        for metric in (
            *METRICS,
            "grid_points",
            "iterations",
            "duration_ratio",
            "jerk_tv",
            "max_pose_error",
            "v_ratio",
            "a_ratio",
            "j_ratio",
            "tau_ratio",
        ):
            values = [float(r[metric]) for r in complete if r.get(metric) not in (None, "")]
            if values:
                result[metric] = float(f"{np.median(values):.9g}")
                if metric == "compute_ms":
                    result["compute_p10_ms"], result["compute_p90_ms"] = np.round(np.percentile(values, [10, 90]), 9)
                if (metric.endswith("_ratio") and metric != "duration_ratio") or metric == "max_pose_error":
                    result["worst_" + metric] = float(f"{max(values):.9g}")
        yield result


def check_limits(solvers, trajectories, limits, count):
    """Dense derivative checks are independent of the timed 2 ms sampler."""
    peaks = np.zeros(len(limits))
    for traj in trajectories:
        ts = np.linspace(0, traj.duration, count)
        for i, bound in enumerate(limits):
            peaks[i] = max(peaks[i], np.max(np.abs(traj(ts, i + 1)) / bound))
    return dict(
        zip(("v_ratio", "a_ratio", "j_ratio")[: len(limits)], peaks, strict=True),
        success=int(all(s.problem_data.limits_satisfied for s in solvers))
        if len(limits) == 3
        else int(max(peaks) <= 1.01),
        grid_points=sum(len(s.problem_data.gridpoints) for s in solvers),
        iterations=sum(s.problem_data.enforcement_iterations for s in solvers),
    )
