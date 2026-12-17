"""Summarize and plot the Ruckig-style comparison.

    python report.py RESULTS_DIR

reads state.csv and waypoints_*.csv (optionally gzipped) from RESULTS_DIR and writes summary_state.csv,
summary_waypoints.csv, state_to_state.png and waypoints.png next to them.
"""

import argparse
import csv
import gzip
from collections import defaultdict
from pathlib import Path

import numpy as np

INK = "#172f46"
MUTED = "#4a6176"
GRID = "#dde3e8"
# One fixed color per library and solver, in the same order in every plot.
STYLE = {
    "Ruckig": ("#f47230", "o", "-"),
    "Ruckig straight line": ("#f47230", "s", "--"),
    "vegam TOPPRA3": ("#257de0", "o", "-"),
    "vegam WaypointSolver": ("#00b894", "D", "-"),
    "vegam TOPPRA": ("#6a4ce2", "o", "-"),
    "vegam TOPPRA (TOPPRA grid)": ("#6a4ce2", "^", "--"),
    "TOPPRA C++": ("#ec4647", "^", "-"),
    "TOPPRA Python": ("#f2a600", "s", "-"),
}


def load(paths):
    rows = []
    for path in paths:
        with (gzip.open if path.suffix == ".gz" else open)(path, "rt") as f:
            rows += list(csv.DictReader(f))
    for r in rows:
        r["ok"] = r["ok"] == "1"
        for key in ("dof", "waypoints", "problem"):
            r[key] = int(r[key])
        for key in ("compute_us", "duration_s", "peak_velocity", "peak_acceleration", "peak_jerk"):
            r[key] = float(r[key]) if r[key] not in ("", "nan") else np.nan
    return rows


def ratios(rows, key, reference):
    """Duration of each row over the reference method's duration on the same input."""
    ref = {
        (r["dof"], r["waypoints"], r["problem"]): r["duration_s"] for r in rows if r["method"] == reference and r["ok"]
    }
    out = defaultdict(list)
    for r in rows:
        k = (r["dof"], r["waypoints"], r["problem"])
        if r["ok"] and k in ref:
            out[(r[key], r["method"])].append(r["duration_s"] / ref[k])
    return {k: np.array(v) for k, v in out.items()}


def percent(rel, xs, method):
    """Percent longer than the reference at the 10th, 50th and 90th percentiles, per x."""
    return {q: [100 * (np.percentile(rel[(x, method)], q) - 1) for x in xs] for q in (10, 50, 90)}


def summarize(rows, key, reference, path):
    groups = defaultdict(list)
    for r in rows:
        groups[(r["dof"], r["waypoints"], r["method"])].append(r)
    ref = {
        (r["dof"], r["waypoints"], r["problem"]): r["duration_s"] for r in rows if r["method"] == reference and r["ok"]
    }
    fields = [
        "dof",
        "waypoints",
        "method",
        "inputs",
        "success_pct",
        "mean_us",
        "median_us",
        "p99_us",
        "worst_us",
        f"duration_vs_{reference.replace(' ', '_')}_median",
        "duration_ratio_p90",
        "duration_ratio_max",
        "peak_velocity_max",
        "peak_acceleration_max",
        "peak_jerk_max",
    ]
    summary = []
    for (dof, count, method), rs in sorted(groups.items(), key=lambda kv: kv[0][:2]):
        ok = [r for r in rs if r["ok"]]
        t = np.array([r["compute_us"] for r in ok])
        rel = np.array(
            [r["duration_s"] / ref[(dof, count, r["problem"])] for r in ok if (dof, count, r["problem"]) in ref]
        )
        summary.append(
            dict(
                zip(
                    fields,
                    [
                        dof,
                        count,
                        method,
                        len(rs),
                        100 * len(ok) / len(rs),
                        t.mean(),
                        np.median(t),
                        np.percentile(t, 99),
                        t.max(),
                        np.median(rel),
                        np.percentile(rel, 90),
                        rel.max(),
                        max(r["peak_velocity"] for r in ok),
                        max(r["peak_acceleration"] for r in ok),
                        np.nanmax([r["peak_jerk"] for r in ok]),
                    ],
                    strict=True,
                )
            )
        )
    with open(path, "w", newline="") as f:
        writer = csv.DictWriter(f, fields, lineterminator="\n")
        writer.writeheader()
        for s in summary:
            writer.writerow({k: (f"{v:.6g}" if isinstance(v, float) else v) for k, v in s.items()})
    return summary


def style_axis(axis, title, xlabel, ylabel):
    axis.set_title(title, loc="left", color=INK, size=12.5, weight="bold", pad=10)
    axis.set_xlabel(xlabel, color=MUTED, size=10)
    axis.set_ylabel(ylabel, color=MUTED, size=10)
    axis.grid(True, color=GRID, linewidth=0.8, which="major")
    axis.set_axisbelow(True)
    for side in ("top", "right"):
        axis.spines[side].set_visible(False)
    for side in ("left", "bottom"):
        axis.spines[side].set_color("#9aa8b5")
    axis.tick_params(colors=MUTED, labelsize=9.5)


def line(axis, x, y, method, label=None, band=None, **kw):
    color, marker, dash = STYLE[method]
    if band is not None:
        axis.fill_between(x, band[0], band[1], color=color, alpha=0.13, linewidth=0)
    axis.plot(
        x,
        y,
        color=color,
        marker=marker,
        linestyle=kw.pop("linestyle", dash),
        linewidth=2,
        markersize=7,
        markeredgecolor="white",
        markeredgewidth=1.2,
        label=label or method,
        **kw,
    )


def legend(axis, **kw):
    axis.legend(frameon=False, labelcolor=INK, **{"fontsize": 9.5, **kw})


def plot_state(rows, summary, out, machine):
    from matplotlib.figure import Figure
    from matplotlib.ticker import FuncFormatter

    methods = ["Ruckig", "Ruckig straight line", "vegam WaypointSolver", "vegam TOPPRA3"]
    dofs = sorted({r["dof"] for r in rows})
    by = {(s["dof"], s["method"]): s for s in summary}
    figure = Figure(figsize=(15, 6.2), facecolor="white")
    axes = figure.subplots(1, 3)
    figure.subplots_adjust(left=0.06, right=0.985, bottom=0.12, top=0.72, wspace=0.27)
    n = len([r for r in rows if r["dof"] == dofs[0] and r["method"] == "Ruckig"])
    figure.text(0.06, 0.935, "State-to-state: vegam vs Ruckig", size=20, color=INK, weight="bold")
    figure.text(
        0.06,
        0.875,
        f"{n:,} random rest-to-rest moves per DoF with Ruckig's input distribution  •  one core of {machine}",
        size=11,
        color=MUTED,
    )

    us = FuncFormatter(lambda v, _: f"{v:g}")
    for axis, stat, title in (
        (axes[0], "mean_us", "Mean computation time"),
        (axes[1], "worst_us", "Worst computation time"),
    ):
        for m in methods:
            line(axis, dofs, [by[(d, m)][stat] for d in dofs], m)
        axis.set_yscale("log")
        axis.yaxis.set_major_formatter(us)
        style_axis(axis, title, "Degrees of freedom", "Time [µs], log scale")
        axis.set_xticks(dofs)
    handles, labels = axes[0].get_legend_handles_labels()
    figure.legend(
        handles,
        labels,
        loc="upper left",
        bbox_to_anchor=(0.055, 0.845),
        ncol=4,
        frameon=False,
        labelcolor=INK,
        fontsize=10.5,
        handlelength=3,
    )

    axis = axes[2]
    pairs = [
        ("vegam TOPPRA3", "Ruckig straight line", "vegam TOPPRA3 / Ruckig, same straight line"),
        ("vegam WaypointSolver", "Ruckig", "vegam WaypointSolver / Ruckig"),
        ("Ruckig straight line", "Ruckig", "Ruckig straight line / Ruckig"),
    ]
    for method, reference, label in pairs:
        rel = ratios(rows, "dof", reference)
        pct = percent(rel, dofs, method)
        line(
            axis,
            dofs,
            pct[50],
            method,
            label=label,
            band=(pct[10], pct[90]),
            zorder=4 if method == "vegam TOPPRA3" else 3,
        )
    axis.axhline(0, color=MUTED, linewidth=1)
    gap = np.median(ratios(rows, "dof", "Ruckig straight line")[(dofs[-1], "vegam TOPPRA3")]) - 1
    axis.annotate(
        f"vegam TOPPRA3: +{100 * gap:.1f}% vs the\nexact optimum on the same line",
        xy=(dofs[-1], 100 * gap),
        xytext=(dofs[-1] - 0.1, 4.2),
        ha="right",
        color=STYLE["vegam TOPPRA3"][0],
        size=9.5,
        arrowprops=dict(arrowstyle="-", color=STYLE["vegam TOPPRA3"][0], lw=1),
    )
    style_axis(axis, "Trajectory duration", "Degrees of freedom", "Longer than reference [%]  (median, 10–90%)")
    axis.set_xticks(dofs)
    legend(axis, loc="upper left", fontsize=9)
    figure.savefig(out, dpi=150)


def plot_waypoints(rows, summary, out, machine, dof):
    from matplotlib.figure import Figure
    from matplotlib.ticker import FuncFormatter

    rows = [r for r in rows if r["dof"] == dof]
    methods = [
        "TOPPRA Python",
        "TOPPRA C++",
        "vegam TOPPRA (TOPPRA grid)",
        "vegam TOPPRA",
        "vegam TOPPRA3",
        "vegam WaypointSolver",
    ]
    counts = sorted({r["waypoints"] for r in rows})
    by = {(s["waypoints"], s["method"]): s for s in summary if s["dof"] == dof}
    n = len([r for r in rows if r["waypoints"] == counts[0] and r["method"] == "TOPPRA C++"])
    figure = Figure(figsize=(15, 6.4), facecolor="white")
    axes = figure.subplots(1, 3)
    figure.subplots_adjust(left=0.06, right=0.985, bottom=0.12, top=0.72, wspace=0.27)
    figure.text(0.06, 0.935, f"Waypoints: vegam vs TOPPRA  ({dof} DoF)", size=20, color=INK, weight="bold")
    figure.text(
        0.06,
        0.875,
        f"{n} random waypoint sets per count  •  velocity and acceleration "
        f"limits, jerk 1000 rad/s³ for vegam's jerk-limited solvers  •  one core of "
        f"{machine}",
        size=11,
        color=MUTED,
    )

    axis = axes[0]
    for m in methods:
        line(axis, counts, [by[(c, m)]["median_us"] / 1000 for c in counts], m)
    axis.set_yscale("log")
    axis.set_xscale("log", base=2)
    axis.xaxis.set_major_formatter(FuncFormatter(lambda v, _: f"{v:g}"))
    axis.set_xticks(counts)
    axis.yaxis.set_major_formatter(FuncFormatter(lambda v, _: f"{v:g}"))
    style_axis(axis, "Median computation time", "Waypoints", "Time [ms], log scale")
    handles, labels = axis.get_legend_handles_labels()
    figure.legend(
        handles,
        labels,
        loc="upper left",
        bbox_to_anchor=(0.055, 0.85),
        ncol=6,
        frameon=False,
        labelcolor=INK,
        fontsize=10.5,
        handlelength=3,
    )

    axis = axes[1]
    rel = ratios(rows, "waypoints", "TOPPRA Python")
    for m in methods[1:]:
        if m == "vegam TOPPRA (TOPPRA grid)":
            continue  # Same durations as TOPPRA C++ by construction.
        pct = percent(rel, counts, m)
        line(axis, counts, pct[50], m, band=(pct[10], pct[90]))
    axis.axhline(0, color=STYLE["TOPPRA Python"][0], linewidth=2, label="TOPPRA Python")
    axis.set_xscale("log", base=2)
    axis.set_xticks(counts)
    axis.xaxis.set_major_formatter(FuncFormatter(lambda v, _: f"{v:g}"))
    style_axis(axis, "Trajectory duration", "Waypoints", "vs TOPPRA Python [%]  (median, 10–90%)")

    axis = axes[2]
    for m in methods:
        if m == "vegam TOPPRA (TOPPRA grid)":
            continue
        worst = [max(by[(c, m)]["peak_velocity_max"], by[(c, m)]["peak_acceleration_max"]) for c in counts]
        line(axis, counts, [100 * (w - 1) for w in worst], m)
    axis.axhline(0, color=MUTED, linewidth=1)
    axis.set_xscale("log", base=2)
    axis.set_xticks(counts)
    axis.xaxis.set_major_formatter(FuncFormatter(lambda v, _: f"{v:g}"))
    style_axis(axis, "Worst sampled limit overshoot", "Waypoints", "Velocity or acceleration over limit [%]")
    vegam = max(
        max(by[(c, m)]["peak_velocity_max"], by[(c, m)]["peak_acceleration_max"])
        for c in counts
        for m in methods
        if m.startswith("vegam") and "grid" not in m
    )
    axis.text(counts[0], 3, f"all vegam solvers ≤ {100 * (vegam - 1):.2f}%", color=STYLE["vegam TOPPRA3"][0], size=9.5)
    figure.savefig(out, dpi=150)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    parser.add_argument("--machine", default="Intel Xeon @ 2.30GHz")
    parser.add_argument("--dof", type=int, default=6, help="DoF shown in waypoints.png")
    args = parser.parse_args()
    d = args.directory
    state = load(sorted(d.glob("state.csv*")))
    summary = summarize(state, "dof", "Ruckig", d / "summary_state.csv")
    plot_state(state, summary, d / "state_to_state.png", args.machine)
    waypoints = load(sorted(d.glob("waypoints_*.csv*")))
    summary = summarize(waypoints, "waypoints", "TOPPRA Python", d / "summary_waypoints.csv")
    plot_waypoints(waypoints, summary, d / "waypoints.png", args.machine, args.dof)


if __name__ == "__main__":
    main()
