"""Tests for the standalone runner and its committed reports."""

import csv
from pathlib import Path

import numpy as np
import pytest

from study import PHASES, positions, summarize
from study_plots import STUDIES, plot
from ur5e.workload import sample_times


def test_stop_sampling_uses_one_clock():
    ends = np.array([0.003, 0.006, 0.007])
    times = sample_times(ends[-1])
    segments = [lambda t: t, lambda t: t + 0.003, lambda t: t + 0.006]
    for segment, duration in zip(segments, np.diff(np.r_[0, ends]), strict=True):
        segment.duration = duration
    np.testing.assert_allclose(positions(segments, ends, times), [0, 0.002, 0.004, 0.006, 0.007])


def test_failed_inputs_count_towards_rates_only():
    common = dict(case="box", method="TOPPRA", robot="ur5", plan_ms=1.0, success=0)
    ok = dict(
        common,
        input=0,
        compute_ms=6,
        preprocessing_ms=1,
        solving_ms=3,
        postprocessing_ms=2,
        common_pass=1,
        collision_free=1,
        duration_s=1.2,
    )
    failed = dict(common, input=1, failure="planning")
    (result,) = summarize([ok, failed])
    assert result["completed"] == 1 and result["compute_ms"] == 6
    assert result["common_pass_pct"] == 50 and result["success_pct"] == 0
    with pytest.raises(ValueError, match="phase times"):
        list(summarize([dict(ok, compute_ms=7)]))


@pytest.mark.parametrize("study", STUDIES)
def test_redraw(study, tmp_path):
    folder = Path(__file__).parent / "results" / "m4-max" / study
    with (folder / "summary.csv").open(newline="") as f:
        rows = list(csv.DictReader(f))
    assert rows and all(float(r["duration_s"]) > 0 and float(r["compute_ms"]) > 0 for r in rows)
    assert all(float(r[k]) >= 0 for r in rows for k in PHASES)
    plot(study, rows, tmp_path / "report.png")
    assert (tmp_path / "report.png").read_bytes().startswith(b"\x89PNG")
