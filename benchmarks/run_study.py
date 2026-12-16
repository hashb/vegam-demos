"""Collect or redraw a standalone vegam benchmark."""

import argparse
import csv
import subprocess
from pathlib import Path

import grid_convergence
import path_blending
import scene_retiming
from study import summarize
from study_plots import STUDIES, plot

PYTHON_STUDIES = {m.__name__: m for m in (grid_convergence, path_blending, scene_retiming)}


def write(path, rows):
    with path.open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=dict.fromkeys(k for row in rows for k in row), lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="study", required=True)
    for name, (title, *_) in STUDIES.items():
        cmd = commands.add_parser(name, help=title)
        cmd.add_argument("--directory", type=Path, default=Path("build") / name)
        cmd.add_argument("--reps", type=int, default=3)
        cmd.add_argument("--warmups", type=int, default=1)
        cmd.add_argument("--plot-only", action="store_true", help="Redraw from summary.csv in --directory")
        if name in ("solver_scaling", "waypoint_quality"):
            cmd.add_argument("--bin-dir", type=Path, default=Path("build/benchmarks"))
            if name == "waypoint_quality":
                cmd.add_argument("--cloud", action="store_true", help="Send synthetic cases to Ruckig Cloud")
        else:
            PYTHON_STUDIES[name].options(cmd)
    args = parser.parse_args()
    if args.reps < 1 or args.warmups < 0:
        parser.error("Use positive reps and nonnegative warmups")
    if getattr(args, "samples", 2) < 2 or getattr(args, "problems", 1) < 1 or getattr(args, "paths", 1) < 1:
        parser.error("Use at least two diagnostic samples and positive problem and path counts")
    if args.study == "scene_retiming" and not args.plot_only and not args.vamp_resources:
        parser.error("Set --vamp-resources to the converted VAMP resources directory")
    out = args.directory
    if not args.plot_only:
        if hasattr(args, "bin_dir"):
            command = [str((args.bin_dir / args.study).resolve()), str(args.reps), str(args.warmups)]
            if getattr(args, "cloud", False):
                command.append("--cloud")
            trials = list(csv.DictReader(subprocess.check_output(command, text=True).splitlines()))
        else:
            trials = list(PYTHON_STUDIES[args.study].run(args))
        if not trials:
            parser.error("No inputs produced any trials")
        summary = list(summarize(trials))
        out.mkdir(parents=True, exist_ok=True)
        write(out / "trials.csv", trials)
        write(out / "summary.csv", summary)
    with (out / "summary.csv").open(newline="") as f:
        rows = list(csv.DictReader(f))

    plot(args.study, rows, out / "report.png")
    print(f"{len(rows)} groups • {out / 'summary.csv'} • {out / 'report.png'}")


if __name__ == "__main__":
    main()
