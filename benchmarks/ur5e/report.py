"""Plot UR5e summaries or regenerate them from local trials without solver dependencies."""

import argparse
import csv
from collections import defaultdict
from pathlib import Path

import numpy as np

STYLES = {
    "vegam": ("vegam", "#007765", "o"),
    "toppra_python": ("TOPPRA Python", "#7950b4", "s"),
    "toppra_cpp": ("TOPPRA C++", "#bb481d", "^"),
    "toppra_cpp_optimized": ("TOPPRA C++ (patched)", "#1463b0", "D"),
}
TITLES = {"cubic": "Cubic spline", "constant": "Constant acceleration"}
PHASES = {
    "preprocessing_ms": "Preprocessing",
    "parameterization_ms": "Solving",
    "construction_ms": "Construction",
    "postprocessing_ms": "Sampling",
}
INK = "#152c40"
SUBTLE = "#4a6176"


def write_csv(filename, rows):
    with filename.open("w", newline="") as out:
        writer = csv.DictWriter(out, fieldnames=rows[0], lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)


def aggregate(rows, per_path):
    groups = defaultdict(list)
    for row in rows:
        case = row["case"] if per_path else "all"
        groups[row["output"], case, row["engine"], int(row["grid_points"])].append(row)
    results = []
    for (output, case, engine, points), group in sorted(groups.items()):
        result = dict(output=output, case=case, engine=engine, grid_points=points, trials=len(group))
        for metric in (
            "samples", "duration_s", "compute_ms", "preprocessing_ms", "solving_ms",
            "postprocessing_ms", "parameterization_ms", "construction_ms",
        ):
            p10, median, p90 = np.percentile([float(r[metric]) for r in group], [10, 50, 90])
            result[metric] = round(float(median), 10)
            if metric.endswith("_ms"):
                result[metric.removesuffix("_ms") + "_p10_ms"] = round(float(p10), 10)
                result[metric.removesuffix("_ms") + "_p90_ms"] = round(float(p90), 10)
        results.append(result)
    return results


def chart(output, pooled, by_path, target):
    from matplotlib.figure import Figure
    from matplotlib.ticker import FixedLocator, FuncFormatter, NullLocator

    fig = Figure(figsize=(14.6, 9.6), facecolor="white")
    fig.text(0.071, 0.942, "UR5e   /   " + TITLES[output], size=23, weight="bold", color=INK)
    fig.text(
        0.071,
        0.905,
        "One continuous move per solve    •    30% → 100% → 30% joint limits    •    Position samples every 2 ms",
        size=12,
        color=SUBTLE,
    )
    layout = fig.add_gridspec(
        2, 12, left=0.075, right=0.969, top=0.78, bottom=0.119, hspace=0.62, wspace=2.0, height_ratios=[1.28, 1]
    )
    points = sorted({r["grid_points"] for r in pooled})
    total = fig.add_subplot(layout[0, :8])
    motion = fig.add_subplot(layout[0, 8:])
    phases = [fig.add_subplot(layout[1, 3 * i : 3 * i + 3]) for i in range(len(PHASES))]

    def style(axis, title, timing=True):
        axis.set_title(title, loc="left", pad=13, fontsize=14, color=INK, weight="bold")
        axis.set_xscale("log")
        axis.set_xlim(points[0] / 1.07, points[-1] * 1.07)
        ticks = [points[0]]
        for p in points[1:-1]:
            if axis is total or (p / ticks[-1] > 1.36 and points[-1] / p > 1.36):
                ticks.append(p)
        if len(points) > 1:
            ticks.append(points[-1])
        axis.set_xticks(ticks, [f"{p:g}" for p in ticks])
        axis.xaxis.set_minor_locator(NullLocator())
        axis.set_xlabel("Grid points", size=11, labelpad=6, color=SUBTLE)
        if timing:
            axis.set_yscale("log")
            lo, hi = axis.get_ylim()
            step = (1, 2, 5) if hi / lo < 160 else (1,)
            values = [k * 10.0**i for i in range(-10, 5) for k in step if lo < k * 10.0**i < hi]
            if len(values) < 2:
                values = np.geomspace(lo, hi, 5)[1:-1]
            axis.yaxis.set_major_locator(FixedLocator(values))
            axis.yaxis.set_major_formatter(FuncFormatter(lambda x, _: f"{x:.8f}".rstrip("0").rstrip(".")))
            axis.yaxis.set_minor_locator(NullLocator())
        axis.tick_params(colors=SUBTLE, labelsize=10, length=0, pad=6)
        axis.spines[:].set_visible(False)
        axis.set_axisbelow(True)
        axis.grid(axis="y", color="#d9e2ec", linewidth=0.9)
        axis.grid(axis="x", color="#edf1f5", linewidth=0.8)

    def draw_timing(axis, title, metric):
        for engine, (label, color, marker) in STYLES.items():
            data = [r for r in pooled if r["engine"] == engine]
            stem = metric.removesuffix("_ms")
            axis.fill_between(
                points,
                [r[stem + "_p10_ms"] for r in data],
                [r[stem + "_p90_ms"] for r in data],
                color=color,
                alpha=0.13,
                linewidth=0,
            )
            axis.plot(
                points,
                [r[metric] for r in data],
                label=label,
                marker=marker,
                color=color,
                markeredgecolor="white",
                markeredgewidth=0.9,
                linewidth=2.15,
                markersize=7,
            )
        style(axis, title)

    draw_timing(total, "Total compute time (ms)", "compute_ms")
    for axis, phase in zip(phases, PHASES, strict=True):
        draw_timing(axis, PHASES[phase] + " (ms)", phase)
    fig.legend(
        *total.get_legend_handles_labels(),
        loc="upper left",
        bbox_to_anchor=(0.065, 0.886),
        frameon=False,
        ncol=4,
        fontsize=11.5,
        labelcolor=INK,
        handlelength=2.5,
        columnspacing=2.3,
    )
    # Durations agree across engines within the preflight tolerance. Show one curve per move.
    for case, marker in zip(sorted({r["case"] for r in by_path}), ("s", "D", "o"), strict=True):
        durations = [
            np.median([r["duration_s"] for r in by_path if r["case"] == case and r["grid_points"] == p]) for p in points
        ]
        motion.plot(points, durations, color=SUBTLE, linewidth=1.9, marker=marker, markersize=5)
        motion.annotate(
            case.capitalize(),
            (points[-1], durations[-1]),
            xytext=(8, 0),
            textcoords="offset points",
            va="center",
            color=INK,
            fontsize=10.5,
            weight="bold",
        )
    style(motion, "Trajectory duration (s)", timing=False)
    motion.set_xlim(right=points[-1] * 2.35)
    motion.margins(y=0.13)
    fig.text(
        0.075,
        0.026,
        "Lines show medians. Shading spans the 10th to 90th percentiles across paths and repeats. "
        "Solving finds path speeds. Construction builds the trajectory.",
        fontsize=10.5,
        color=SUBTLE,
    )
    fig.savefig(target, dpi=135)


def read_summary(filename):
    with filename.open(newline="") as f:
        return [
            {k: v if k in ("engine", "case", "output") else float(v) for k, v in row.items()}
            for row in csv.DictReader(f)
        ]


def summarize(directory):
    trials = directory / "trials.csv"
    if trials.exists():
        with trials.open(newline="") as f:
            rows = list(csv.DictReader(f))
        write_csv(directory / "summary.csv", aggregate(rows, per_path=True))
        write_csv(directory / "scaling.csv", aggregate(rows, per_path=False))

    pooled = read_summary(directory / "scaling.csv")
    by_path = read_summary(directory / "summary.csv")
    for output in sorted({r["output"] for r in pooled}):
        chart(
            output,
            [r for r in pooled if r["output"] == output],
            [r for r in by_path if r["output"] == output],
            directory / f"{output}.png",
        )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    summarize(parser.parse_args().directory)
