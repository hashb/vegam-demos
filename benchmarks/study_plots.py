"""Plot a standalone benchmark from its summary CSV."""

import numpy as np

STUDIES = {
    "solver_scaling": ("Solver scaling", "Requested grid points", "a_ratio", "Peak acceleration / limit"),
    "waypoint_quality": (
        "Waypoint accuracy and smoothness",
        "Wave and random paths  •  joints × waypoints",
        "jerk_tv",
        "Normalized jerk variation",
    ),
    "grid_convergence": ("Grid convergence", "Intervals per spline segment", "a_ratio", "Peak acceleration / limit"),
    "path_blending": ("Waypoint blending", "Waypoint count", "duration_s", "Duration saved vs stops (%)"),
    "scene_retiming": ("MotionBenchMaker retiming", "Scene family", "common_pass_pct", "Shared checks passed (%)"),
}

INK = "#172f46"
MUTED = "#4a6176"
STYLES = {
    "TOPPRA": ("#bb481d", "^"),
    "TOPPRA3": ("#007765", "o"),
    "TOPPRA Python": ("#7950b4", "s"),
    "TOPPRA3 + enforcement": ("#1463b0", "D"),
    "RuckigCloud": ("#bb481d", "^"),
    "TOPPRA3 + deviation": ("#1463b0", "D"),
    "WaypointSolver": ("#1463b0", "D"),
}


def heatmap(axis, values, methods, cases, left):
    from matplotlib.colors import LinearSegmentedColormap

    colors = LinearSegmentedColormap.from_list("ocean", ["#eef7f7", "#9bd6cd", "#04635d"])
    image = axis.imshow(values, aspect="auto", cmap=colors)
    for (i, j), value in np.ndenumerate(values):
        label = "–" if not np.isfinite(value) else f"{value:.3g}"
        color = "white" if np.isfinite(value) and image.norm(value) > 0.76 else INK
        axis.text(j, i, label, ha="center", va="center", color=color, size=9)
    axis.set_xticks(range(len(cases)), cases)
    axis.set_yticks(range(len(methods)), methods if left else [])


def plot(study, rows, target):
    from matplotlib.figure import Figure
    from matplotlib.ticker import FuncFormatter, MaxNLocator, NullFormatter, NullLocator

    title, subtitle, quality, label = STUDIES[study]
    if study == "scene_retiming":
        title += "   /   " + rows[0]["robot"].upper()
    cases = list(dict.fromkeys(r["case"] for r in rows))
    methods = list(dict.fromkeys(r["method"] for r in rows))
    data = {(r["method"], r["case"]): r for r in rows}
    heat = study == "path_blending"
    categorical = study in ("waypoint_quality", "scene_retiming")
    figure = Figure(figsize=(15, 9), facecolor="white")
    axes = figure.subplots(2, 3)
    left = 0.145 if heat or categorical else 0.075
    figure.subplots_adjust(left=left, right=0.97, bottom=0.11, top=0.775, hspace=0.44, wspace=0.32)
    figure.text(0.055, 0.935, title, size=23, color=INK, weight="bold")
    figure.text(
        0.055, 0.892, subtitle + "    •    Joint positions every 2 ms    •    Median timings", size=12, color=MUTED
    )
    metrics = [
        ("compute_ms", "Total compute (ms)"),
        ("duration_s", "Trajectory duration (s)"),
        (quality, label),
        ("preprocessing_ms", "Preprocessing (ms)"),
        ("solving_ms", "Solving (ms)"),
        ("postprocessing_ms", "Postprocessing (ms)"),
    ]
    numeric = not (categorical or heat) and all(c.isdigit() for c in cases)
    indices = np.array(cases, dtype=int) if numeric else np.arange(len(cases))
    for i, (axis, (metric, heading)) in enumerate(zip(axes.flat, metrics, strict=True)):
        axis.set_title(heading, loc="left", weight="bold", size=13, color=INK, pad=12)
        axis.tick_params(colors=MUTED, length=0, labelsize=9, pad=6)
        axis.spines[:].set_visible(False)
        values = np.array([[float(data.get((m, c), {}).get(metric) or "nan") for c in cases] for m in methods])
        if heat:
            if i == 2:
                values = 100 * (1 - values / values[methods.index("Stop at each")])
            heatmap(axis, values, methods, cases, i % 3 == 0)
            continue
        if categorical:
            labels = [
                s.replace("-", "  ").replace("x", "×") if study == "waypoint_quality" else s.replace("_", " ")
                for s in cases
            ]
            axis.set_yticks(indices, labels if i % 3 == 0 else [])
            axis.set_ylim(len(cases) - 0.45, -0.55)
            scale = axis.xaxis
        else:
            if numeric:
                axis.set_xscale("log")
                axis.xaxis.set_minor_locator(NullLocator())
            axis.set_xticks(indices, cases)
            scale = axis.yaxis
        finite = values[np.isfinite(values)]
        if metric.endswith("_ms") and len(finite) and min(finite) > 0 and max(finite) / min(finite) > 35:
            if categorical:
                axis.set_xscale("log")
            else:
                axis.set_yscale("log")
            axis.tick_params(which="minor", length=0)
            scale.set_major_formatter(FuncFormatter(lambda x, _: f"{x:g}"))
            scale.set_minor_formatter(NullFormatter())
        else:
            scale.set_major_locator(MaxNLocator(nbins=5, min_n_ticks=3))
        if metric == "common_pass_pct":
            axis.set_xlim(max(-3, np.min(finite) - 5), 103)
        axis.grid(color="#e1e9f0", linewidth=0.8)
        axis.set_axisbelow(True)
        for j, (m, line) in enumerate(zip(methods, values, strict=True)):
            color, marker = STYLES[m]
            offset = (j - (len(methods) - 1) / 2) * 0.23
            if categorical:
                x, y = line, indices + offset
            else:
                x, y = indices, line
            axis.plot(
                x,
                y,
                label=("vegam " + m if m in ("TOPPRA", "TOPPRA3") and study == "scene_retiming" else m),
                color=color,
                marker=marker,
                markeredgewidth=0.8,
                markeredgecolor="white",
                ms=7,
                linewidth=2,
                linestyle="none" if categorical else "-",
            )
            if metric == "compute_ms":
                lo, hi = ([float(data[m, c].get(f"compute_p{p}_ms") or "nan") for c in cases] for p in [10, 90])
                if categorical:
                    axis.hlines(y, lo, hi, color=color, alpha=0.5, lw=2)
                else:
                    axis.fill_between(x, lo, hi, color=color, alpha=0.13)
        if quality == "a_ratio" and metric == quality:
            axis.axhline(1, color=MUTED, linestyle="--", lw=1)
        if not len(finite):
            axis.text(0.5, 0.5, "No completed trials", transform=axis.transAxes, ha="center", color=MUTED)
    if heat:
        figure.text(
            0.055,
            0.847,
            "Tolerances in radians    •    Each panel has its own color scale    •    Dash = no result",
            color=MUTED,
            size=11,
        )
        note = "The 40-waypoint paths use a smaller amplitude. Line deviation runs stop at 20 waypoints."
    else:
        figure.legend(
            *axes[0, 0].get_legend_handles_labels(),
            loc="upper left",
            bbox_to_anchor=(0.048, 0.87),
            ncol=4,
            fontsize=11,
            frameon=False,
            labelcolor=INK,
        )
        note = "Total compute shows the 10th–90th percentile range. "
        note += {
            "scene_retiming": "Shared checks exclude jerk. Only TOPPRA3 constrains jerk.",
            "waypoint_quality": "Jerk variation uses each joint’s limit. Lower means smoother.",
            "grid_convergence": "The dashed line marks the acceleration limit. Peaks are sampled outside the timer.",
            "solver_scaling": "The dashed line marks the acceleration limit. Unchecked runs may exceed it.",
        }[study]
    figure.text(0.055, 0.032, note, color=MUTED, size=10.5)
    figure.savefig(target, dpi=120)
