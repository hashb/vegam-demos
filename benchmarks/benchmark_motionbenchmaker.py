"""Benchmark vegam (TOPPRA3 / TOPPRA) vs toppra on MotionBenchMaker problems (VAMP).

Plans collision-free paths with VAMP, fits collision-free clamped cubic splines,
and compares duration, runtime, peak limit ratios, and success rate (collision-free
and within 1% of all limits). Supports ``--torque`` (Pinocchio), ``--deviation``,
``--json``, ``--plot``, and ``--plot-only``.

Setup:
    pip install pyvegam toppra vamp-planner fire tqdm pyyaml matplotlib  # pin for --torque
    git clone https://github.com/KavrakiLab/vamp
    python vamp/resources/problem_tar_to_pkl_json.py --robot panda
"""

import argparse
import json
import os
import pickle
import platform
import sys
import time

import numpy as np

# Joint limits (Panda: Franka datasheet; UR5: UR datasheet for v/tau, a/j assumed).
ROBOTS = {
    "panda": dict(
        vlim=[2.175, 2.175, 2.175, 2.175, 2.61, 2.61, 2.61],
        alim=[15.0, 7.5, 10.0, 12.5, 15.0, 20.0, 20.0],
        jlim=[7500.0, 3750.0, 5000.0, 6250.0, 7500.0, 10000.0, 10000.0],
        tau_lim=[87.0, 87.0, 87.0, 87.0, 12.0, 12.0, 12.0],
        urdf="panda/panda.urdf",
    ),
    "ur5": dict(
        vlim=[np.pi] * 6,
        alim=[8.0] * 6,
        jlim=[200.0] * 6,
        tau_lim=[150.0, 150.0, 150.0, 28.0, 28.0, 28.0],
        urdf="ur5/ur5.urdf",
    ),
}

TOLERANCE = 1.01
CURVE_SAMPLES = 400


def timed(f, reps):
    best = np.inf
    for _ in range(reps):
        t0 = time.perf_counter()
        result = f()
        best = min(best, time.perf_counter() - t0)
    return best * 1e3, result


def chord_spline(cls, waypoints, *, native=False):
    """Clamped cubic spline through the waypoints, parametrized on [0, 1] by
    the cumulative joint-space distance."""
    d = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(waypoints, axis=0), axis=1))]
    ss = d / d[-1]
    if native:
        return cls(waypoints, ss, bc_type="clamped"), ss
    return cls(ss, waypoints, bc_type="clamped"), ss


def densify(waypoints, k):
    """Insert k - 1 evenly spaced points on each polyline segment."""
    pts = [waypoints[0]]
    for a, b in zip(waypoints[:-1], waypoints[1:], strict=False):
        pts.extend(a + (b - a) * t for t in np.linspace(0, 1, k + 1)[1:])
    return np.array(pts)


def path_valid(vamp_module, env, q):
    """Checks every configuration and the straight motions between consecutive
    samples (VAMP subdivides each at its collision-checking resolution)."""
    q = q.astype(np.float32)
    return all(vamp_module.validate_motion(a, b, env, True) for a, b in zip(q[:-1], q[1:], strict=False))


def sample(traj, n):
    """Samples q, qd, qdd, qddd of a vegam or toppra trajectory at n times."""
    ts = np.linspace(0, traj.duration, n)
    q, qd, qdd = (traj(ts, order) for order in range(3))
    try:
        qddd = traj(ts, 3)
    except ValueError:  # toppra's output is a cubic spline in time: jerk by differences
        qddd = np.gradient(qdd, ts, axis=0)
    return ts, [q, qd, qdd, qddd]


def metrics(ts, samples, limits, inverse_dynamics=None):
    """Largest ratios (value / limit) over the samples, and the ratio curves of
    each order (the largest over the joints at each time) for plotting."""
    q, qd, qdd, qddd = samples
    out, curves = {}, {}
    for name, x, lim in zip(("v", "a", "j"), (qd, qdd, qddd), limits[:3], strict=False):
        r = np.max(np.abs(x) / lim, axis=1)
        out[name], curves[name] = float(r.max()), r
    if inverse_dynamics is not None:
        step = max(1, len(ts) // 1000)
        tau = np.array([inverse_dynamics(*x) for x in zip(q[::step], qd[::step], qdd[::step], strict=False)])
        r = np.max(np.abs(tau) / limits[3], axis=1)
        out["tau"], curves["tau"] = float(r.max()), np.interp(ts, ts[::step], r)
    keep = np.linspace(0, len(ts) - 1, CURVE_SAMPLES).astype(int)
    curves = dict(t=ts[keep].tolist(), **{k: v[keep].tolist() for k, v in curves.items()})
    return out, curves


def load_dynamics(urdf, joint_names):
    """Inverse dynamics of the arm joints (other joints, e.g. fingers, locked)."""
    import pinocchio as pin

    full = pin.buildModelFromUrdf(urdf)
    lock = [full.getJointId(n) for n in full.names[1:] if n not in joint_names]
    model = pin.buildReducedModel(full, lock, pin.neutral(full)) if lock else full
    assert list(model.names[1:]) == list(joint_names), model.names[1:]
    data = model.createData()
    return lambda q, qd, qdd: pin.rnea(model, data, q, qd, qdd)


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument(
        "--vamp-resources",
        help="the resources/ directory of a VAMP checkout, with the problems converted by problem_tar_to_pkl_json.py",
    )
    parser.add_argument("--robot", choices=sorted(ROBOTS), default="panda")
    parser.add_argument("--scene", nargs="*", default=[], help="problem families (default: all seven)")
    parser.add_argument("--problems", type=int, default=20, help="problems per family (at most 100)")
    parser.add_argument(
        "--baselines",
        nargs="*",
        choices=["toppra"],
        default=["toppra"],
        help="default: toppra; pass no value to skip it",
    )
    parser.add_argument("--gridpoints-per-segment", type=int, default=20)
    parser.add_argument(
        "--max-densify", type=int, default=3, help="halvings of the polyline segments tried when a path collides"
    )
    parser.add_argument("--alim", type=float, nargs="*", help="override acceleration limits")
    parser.add_argument("--jlim", type=float, nargs="*", help="override jerk limits")
    parser.add_argument(
        "--speed-scale", type=float, default=1.0, help="scale of the velocity, acceleration and jerk limits"
    )
    parser.add_argument(
        "--torque", action="store_true", help="add joint torque limits (needs Pinocchio: pip install pin)"
    )
    parser.add_argument(
        "--deviation",
        type=float,
        default=0.0,
        help="also run TOPPRA3 with this path_deviation [rad] and check that its output path is collision-free",
    )
    parser.add_argument("--reps", type=int, default=3, help="timing repetitions (best of)")
    parser.add_argument("--samples", type=int, default=4001, help="samples per trajectory for the limit ratios")
    parser.add_argument("--json", help="write per-problem results to this file")
    parser.add_argument(
        "--plot", help="draw the results to this image (and <name>_examples.<ext> for the example trajectories)"
    )
    parser.add_argument("--plot-only", metavar="JSON", help="only redraw --plot from a --json file of an earlier run")
    args = parser.parse_args()

    if args.plot_only:
        with open(args.plot_only) as f:
            saved = json.load(f)
        plot(saved["meta"], saved["results"], args.plot or os.path.splitext(args.plot_only)[0] + ".png")
        return
    if not args.vamp_resources:
        parser.error("--vamp-resources is required")

    import vamp

    import vegam
    import vegam.algorithm
    import vegam.constraint

    spec = ROBOTS[args.robot]
    with open(os.path.join(args.vamp_resources, args.robot, "problems.pkl"), "rb") as f:
        problems = pickle.load(f)
    vamp_module, planner, plan_settings, simp_settings = vamp.configure_robot_and_planner_with_kwargs(
        args.robot, "rrtc"
    )
    sampler = vamp_module.halton()

    s = args.speed_scale
    vlim = s * np.array(spec["vlim"])
    alim = s * np.array(args.alim if args.alim else spec["alim"]) * np.ones_like(vlim)
    jlim = s * np.array(args.jlim if args.jlim else spec["jlim"]) * np.ones_like(vlim)
    tau_lim = np.array(spec["tau_lim"])
    limits = (vlim, alim, jlim, tau_lim)
    inverse_dynamics = None
    if args.torque:
        inverse_dynamics = load_dynamics(os.path.join(args.vamp_resources, spec["urdf"]), problems["joints"])

    vg = vegam.constraint
    vegam_pcs = [vg.JointVelocity(vlim), vg.JointAcceleration(alim), vg.JointJerk(jlim)]
    if inverse_dynamics is not None:
        vegam_pcs.append(vg.JointTorque(inverse_dynamics, tau_lim))
    if "toppra" in args.baselines:
        import toppra
        import toppra.algorithm
        import toppra.constraint

        tc = toppra.constraint
        toppra_pcs = [
            tc.JointVelocityConstraint(np.stack([-vlim, vlim], 1)),
            tc.JointAccelerationConstraint(np.stack([-alim, alim], 1)),
        ]
        if inverse_dynamics is not None:
            toppra_pcs.append(
                tc.JointTorqueConstraint(inverse_dynamics, np.stack([-tau_lim, tau_lim], 1), np.zeros(len(vlim)))
            )

    def record(row, method, ms, duration, ts, samples, collision_free=True):
        m, curves = metrics(ts, samples, limits, inverse_dynamics)
        within = all(v <= TOLERANCE for v in m.values())
        row[method] = dict(
            ms=ms, T=duration, collision_free=collision_free, success=bool(collision_free and within), **m
        )
        row.setdefault("curves", {})[method] = curves

    scenes = args.scene or list(problems["problems"])
    print(
        f"robot={args.robot} vlim={vlim.tolist()} alim={alim.tolist()} jlim={jlim.tolist()}"
        + (f" tau_lim={tau_lim.tolist()}" if args.torque else "")
        + f" baselines={args.baselines}"
    )
    rows = []
    for scene in scenes:
        scene_rows = []
        for index, data in enumerate(problems["problems"][scene][: args.problems]):
            if not data["valid"]:
                continue
            row = dict(scene=scene, index=index)
            scene_rows.append(row)
            env = vamp.problem_dict_to_vamp(data)
            sampler.reset()
            t0 = time.perf_counter()
            result = planner(data["start"], data["goals"], env, plan_settings, sampler)
            if not result.solved:
                row["status"] = "plan failed"
                continue
            polyline = vamp_module.simplify(result.path, env, simp_settings, sampler).path.numpy()
            row["plan_ms"] = (time.perf_counter() - t0) * 1e3
            polyline = polyline[np.r_[True, np.linalg.norm(np.diff(polyline, axis=0), axis=1) > 1e-9]]
            row["polyline"] = polyline.astype(float).tolist()
            row["env"] = env
            row["status"] = "ok"

            # A collision-free spline through the (possibly densified) waypoints.
            for level in range(args.max_densify + 1):
                waypoints = densify(np.array(row["polyline"]), 2**level)
                path, ss = chord_spline(vegam.SplineInterpolator, waypoints, native=True)
                if path_valid(vamp_module, env, path(np.linspace(0, 1, 2001))):
                    break
            else:
                row["vegam"] = dict(failure="spline collides")
                continue
            row["densify"] = 2**level
            # Evenly spaced per spline segment to avoid sliver intervals near breakpoints.
            g = args.gridpoints_per_segment
            grid = np.r_[
                np.concatenate([np.linspace(a, b, g + 1)[:-1] for a, b in zip(ss[:-1], ss[1:], strict=False)]), 1.0
            ]

            second = vegam.algorithm.TOPPRA(
                path, [pc for pc in vegam_pcs if not isinstance(pc, vg.JointJerk)], gridpoints=grid
            )
            # Like toppra below: one solve, output not checked between gridpoints.
            second.set_limit_enforcement(max_iterations=0)
            t2, traj2 = timed(second.compute_trajectory, args.reps)
            if traj2 is not None:
                row["vegam_toppra"] = dict(ms=t2, T=traj2.duration)

            ours = vegam.algorithm.TOPPRA3(path, vegam_pcs, gridpoints=grid)
            t_ours, traj = timed(ours.compute_trajectory, args.reps)
            if traj is None:
                row["vegam"] = dict(failure="vegam: " + ours.error_message.strip())
            else:
                record(row, "vegam", t_ours, traj.duration, *sample(traj, args.samples))
                row["vegam"]["limits_satisfied"] = bool(ours.problem_data.limits_satisfied)

            if "toppra" in args.baselines:
                ref_path, _ = chord_spline(toppra.SplineInterpolator, waypoints)
                ref = toppra.algorithm.TOPPRA(toppra_pcs, ref_path, gridpoints=grid)
                t_ref, traj_ref = timed(lambda: ref.compute_trajectory(0, 0), args.reps)
                if traj_ref is None:
                    row["toppra"] = dict(failure="toppra failed")
                else:
                    record(row, "toppra", t_ref, traj_ref.duration, *sample(traj_ref, args.samples))

            if args.deviation > 0:
                dev = vegam.algorithm.TOPPRA3(path, vegam_pcs, gridpoints=grid, path_deviation=args.deviation)
                t_dev, traj_dev = timed(dev.compute_trajectory, args.reps)
                if traj_dev is not None:
                    ts, samples = sample(traj_dev, args.samples)
                    record(
                        row,
                        "vegam_deviation",
                        t_dev,
                        traj_dev.duration,
                        ts,
                        samples,
                        path_valid(vamp_module, env, samples[0][::2]),
                    )

        # Keep the curves of the first problem every method solved only.
        example = next(
            (r for r in scene_rows if r.get("curves") and all(m in r["curves"] for m in ["vegam"] + args.baselines)),
            None,
        )
        for r in scene_rows:
            r.pop("env", None)
            if r is not example:
                r.pop("curves", None)
        report(args.robot, scene, scene_rows, args)
        rows.extend(scene_rows)
    print()
    report(args.robot, "all", rows, args)

    meta = dict(
        robot=args.robot,
        limits=dict(vlim=vlim.tolist(), alim=alim.tolist(), jlim=jlim.tolist(), tau_lim=tau_lim.tolist()),
        torque=args.torque,
        baselines=args.baselines,
        deviation=args.deviation,
        args=vars(args),
        python=sys.version.split()[0],
        machine=platform.processor() or platform.machine(),
    )
    if args.json:
        with open(args.json, "w") as f:
            json.dump(dict(meta=meta, results=rows), f, indent=1)
    if args.plot:
        plot(meta, rows, args.plot)


def methods_of(meta):
    out = ["vegam"] + list(meta["baselines"])
    return out + (["vegam_deviation"] if meta.get("deviation", 0) > 0 else [])


def median(values, fmt="{:.3g}"):
    values = [v for v in values if v is not None]
    return fmt.format(np.median(values)) if values else "-"


def report(robot, scene, rows, args):
    planned = [r for r in rows if r.get("status") == "ok"]
    line = f"{robot:>5} {scene:>17}: planned {len(planned)}/{len(rows)} in {median([r['plan_ms'] for r in planned])} ms"
    for method in ["vegam"] + args.baselines + (["vegam_deviation"] if args.deviation else []):
        done = [r for r in planned if "T" in r.get(method, {})]
        ok = [r for r in done if r[method]["success"]]
        line += (
            f" | {method}: success {len(ok)}/{len(planned)}"
            f", {median([r[method]['ms'] for r in done])} ms"
            f", T {median([r[method]['T'] for r in done])} s"
        )
        if method != "vegam":
            both = [r for r in done if "T" in r.get("vegam", {})]
            line += f", T_vegam/T {median([r['vegam']['T'] / r[method]['T'] for r in both])}"
        peaks = " ".join(
            f"{k} {median([r[method][k] for r in done], '{:.3f}')}"
            for k in ("v", "a", "j", "tau")
            if done and k in done[0][method]
        )
        line += f", median peaks {peaks}"
        failures = {}
        for r in planned:
            reason = r.get(method, {}).get("failure")
            if reason is None and r.get(method, {}).get("success") is False:
                reason = "limits exceeded" if r[method]["collision_free"] else "collides"
            if reason:
                reason = reason.split("(")[0].strip()
                failures[reason] = failures.get(reason, 0) + 1
        if failures:
            line += f" {failures}"
    print(line, flush=True)


COLORS = {"vegam": "#2a78d6", "toppra": "#eb6834", "vegam_deviation": "#2a78d6"}
LABELS = {"vegam": "vegam TOPPRA3", "toppra": "toppra", "vegam_deviation": "vegam + path_deviation"}
SURFACE, INK, INK2, GRID = "#fcfcfb", "#0b0b0b", "#52514e", "#e4e3df"


def style(ax, title):
    ax.set_facecolor(SURFACE)
    ax.set_title(title, loc="left", fontsize=11, color=INK)
    ax.grid(True, axis="y", color=GRID, linewidth=0.8)
    ax.set_axisbelow(True)
    for side in ("top", "right"):
        ax.spines[side].set_visible(False)
    for side in ("left", "bottom"):
        ax.spines[side].set_color(INK2)
    ax.tick_params(colors=INK2, labelsize=9)


def boxes(ax, groups, methods, positions_of, width):
    """One box per (group, method); groups is a list of {method: values}."""
    for k, method in enumerate(methods):
        data = [g.get(method, []) for g in groups]
        pos = [positions_of(i, k) for i in range(len(groups))]
        keep = [(d, p) for d, p in zip(data, pos, strict=False) if len(d)]
        if not keep:
            continue
        bp = ax.boxplot(
            [d for d, _ in keep],
            positions=[p for _, p in keep],
            widths=width,
            whis=(5, 95),
            showfliers=False,
            patch_artist=True,
        )
        for patch in bp["boxes"]:
            patch.set(
                facecolor=COLORS[method],
                edgecolor=COLORS[method],
                alpha=0.85,
                hatch="//" if method == "vegam_deviation" else None,
            )
        for part in ("whiskers", "caps"):
            for line in bp[part]:
                line.set(color=COLORS[method], linewidth=1.2)
        for line in bp["medians"]:
            line.set(color=SURFACE, linewidth=2)


def plot(meta, rows, filename):
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Patch

    methods = methods_of(meta)
    scenes = list(dict.fromkeys(r["scene"] for r in rows))
    planned = [r for r in rows if r.get("status") == "ok"]
    solved = lambda m, rs: [r for r in rs if "T" in r.get(m, {})]
    title = f"MotionBenchMaker, {meta['robot']}: VAMP paths timed by vegam TOPPRA3" + (
        " with torque limits" if meta.get("torque") else ""
    )

    fig, axes = plt.subplots(2, 2, figsize=(14, 9), facecolor=SURFACE)
    fig.suptitle(title, x=0.01, ha="left", fontsize=13, color=INK)

    # 1. Duration of vegam relative to each other method, per scene.
    ax = axes[0, 0]
    others = [m for m in methods if m != "vegam"]
    groups = [
        {
            m: [r["vegam"]["T"] / r[m]["T"] for r in solved(m, solved("vegam", planned)) if r["scene"] == sc]
            for m in others
        }
        for sc in scenes
    ]
    w = 0.8 / max(1, len(others))
    boxes(ax, groups, others, lambda i, k: i + (k - (len(others) - 1) / 2) * w, w * 0.85)
    ax.axhline(1.0, color=INK2, linewidth=1, linestyle="--")
    ax.set_xticks(range(len(scenes)), [sc.replace("_", "\n") for sc in scenes])
    ax.set_ylabel("T_vegam / T_other  (< 1: vegam faster)", color=INK2)
    style(ax, "Trajectory duration relative to vegam TOPPRA3")

    # 2. Computation time, all scenes (ECDF, log scale).
    ax = axes[0, 1]
    series = [("VAMP plan + simplify", [r["plan_ms"] for r in planned], INK2, "-")]
    series += [
        (LABELS[m], [r[m]["ms"] for r in solved(m, planned)], COLORS[m], ":" if m == "vegam_deviation" else "-")
        for m in methods
    ]
    for label, values, color, ls in series:
        if values:
            v = np.sort(values)
            ax.step(
                v,
                np.arange(1, len(v) + 1) / len(v),
                where="post",
                color=color,
                linestyle=ls,
                linewidth=2,
                label=f"{label} (median {np.median(v):.3g} ms)",
            )
    ax.set_xscale("log")
    ax.set_xlabel("computation time [ms]", color=INK2)
    ax.set_ylabel("fraction of problems", color=INK2)
    ax.legend(fontsize=8, frameon=False, loc="lower right", labelcolor=INK)
    style(ax, "Computation time (empirical CDF)")

    # 3. Peak limit ratios, all scenes.
    ax = axes[1, 0]
    quantities = [q for q in ("v", "a", "j", "tau") if any(q in r.get("vegam", {}) for r in planned)]
    groups = [{m: [r[m][q] for r in solved(m, planned) if q in r[m]] for m in methods} for q in quantities]
    w = 0.8 / len(methods)
    position = lambda i, k: i + (k - (len(methods) - 1) / 2) * w
    boxes(ax, groups, methods, position, w * 0.85)
    ax.axhline(1.0, color=INK2, linewidth=1, linestyle="--")
    # Linear around 1 so that small overshoots show; larger values are
    # clipped, with their median written at the top.
    top = 1.3
    ax.set_ylim(0.8, top)
    for i, g in enumerate(groups):
        for k, m in enumerate(methods):
            if len(g.get(m, [])) and np.median(g[m]) > top:
                ax.annotate(
                    f"median\n{np.median(g[m]):.3g}x",
                    (position(i, k), top),
                    xytext=(0, -4),
                    textcoords="offset points",
                    ha="center",
                    va="top",
                    fontsize=7,
                    color=INK,
                )
    names = dict(v="velocity", a="acceleration", j="jerk", tau="torque")
    ax.set_xticks(range(len(quantities)), [names[q] for q in quantities])
    ax.set_ylabel("peak |value| / limit (boxes 25-75 %, whiskers 5-95 %)", color=INK2)
    style(ax, "Peak limit ratios (1 = at the limit)")

    # 4. Success rate per scene.
    ax = axes[1, 1]
    for k, m in enumerate(methods):
        rates = [
            100 * np.mean([r.get(m, {}).get("success", False) for r in planned if r["scene"] == sc]) for sc in scenes
        ]
        x = np.arange(len(scenes)) + (k - (len(methods) - 1) / 2) * w
        bars = ax.bar(
            x,
            rates,
            width=w * 0.85,
            color=COLORS[m],
            label=LABELS[m],
            hatch="//" if m == "vegam_deviation" else None,
            edgecolor=SURFACE,
        )
        for b, rate in zip(bars, rates, strict=False):
            ax.text(b.get_x() + b.get_width() / 2, rate + 1, f"{rate:.0f}", ha="center", fontsize=7, color=INK2)
    ax.set_ylim(0, 108)
    ax.set_xticks(range(len(scenes)), [sc.replace("_", "\n") for sc in scenes])
    ax.set_ylabel("% of planned problems", color=INK2)
    style(ax, "Success: collision-free and within 1 % of every limit")
    fig.legend(
        handles=[
            Patch(facecolor=COLORS[m], label=LABELS[m], hatch="//" if m == "vegam_deviation" else None) for m in methods
        ],
        loc="upper right",
        ncol=len(methods),
        frameon=False,
        fontsize=9,
        labelcolor=INK,
    )
    fig.tight_layout(rect=(0, 0, 1, 0.97))
    fig.savefig(filename, dpi=130, facecolor=SURFACE)
    plt.close(fig)
    print(f"wrote {filename}")

    # Example trajectories: the largest ratio over the joints along time.
    examples = [r for r in rows if r.get("curves")]
    if not examples:
        return
    quantities = [q for q in ("v", "a", "j", "tau") if q in examples[0]["curves"]["vegam"]]
    fig, axes = plt.subplots(
        len(quantities),
        len(examples),
        squeeze=False,
        facecolor=SURFACE,
        figsize=(3.2 * len(examples), 2.0 * len(quantities) + 0.8),
        sharey="row",
    )
    for c, r in enumerate(examples):
        for q_i, q in enumerate(quantities):
            ax = axes[q_i, c]
            for m in methods:
                curve = r["curves"].get(m)
                if curve and q in curve:
                    ax.plot(
                        curve["t"],
                        curve[q],
                        color=COLORS[m],
                        linewidth=1.5,
                        linestyle=":" if m == "vegam_deviation" else "-",
                        label=LABELS[m],
                    )
            ax.axhline(1.0, color=INK2, linewidth=0.8, linestyle="--")
            style(ax, f"{r['scene']} #{r['index']}" if q_i == 0 else "")
            if c == 0:
                ax.set_ylabel(f"{names[q]} / limit", color=INK2)
            if q_i == len(quantities) - 1:
                ax.set_xlabel("time [s]", color=INK2)
            if q == "j":
                ax.set_yscale("log")
                ax.set_ylim(1e-3, 30)
    axes[0, 0].legend(fontsize=7, frameon=False, labelcolor=INK)
    fig.suptitle(
        "Example trajectories: largest |value| / limit over the joints", x=0.01, ha="left", fontsize=12, color=INK
    )
    fig.tight_layout()
    stem, ext = os.path.splitext(filename)
    fig.savefig(f"{stem}_examples{ext}", dpi=110, facecolor=SURFACE)
    plt.close(fig)
    print(f"wrote {stem}_examples{ext}")


if __name__ == "__main__":
    main()
