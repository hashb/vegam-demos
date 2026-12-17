"""Regression checks for the UR5e fixtures and timing boundaries."""

import numpy as np
import pytest
from report import aggregate
from run import OUTPUTS, PATHS, compat, prepare, solve, trial
from workload import ACCELERATION, CASES, CYCLE, VELOCITY, sample_times, scale

import vegam.constraint


@pytest.mark.parametrize("duration", [0.0003, CYCLE, 0.01, 1.776, 1.7791])
def test_sampling_clock(duration):
    times = sample_times(duration)
    np.testing.assert_array_equal(times[:-1], np.arange(len(times) - 1) * CYCLE)
    assert times[-1] == duration
    assert 0 < times[-1] - times[-2] <= CYCLE + 1e-14


def test_limit_ramps():
    grid = np.array([0, 0.2, 0.25, 0.3, 0.5, 0.7, 0.75, 0.8, 1])
    np.testing.assert_allclose(scale(grid), [0.3, 0.3, 0.65, 1, 1, 1, 0.65, 0.3, 0.3])


@pytest.mark.parametrize("case", CASES)
def test_vertical_legs_and_scaled_limits(case):
    path, solver = prepare(compat, PATHS[case], 161)
    for lo, displacement in [(0, -0.12), (0.8, 0.12)]:
        pan, lift, elbow, wrist, pitch, roll = path(np.linspace(lo, lo + 0.2, 1001)).T
        # Fixed wrist orientation makes tool displacement equal to wrist displacement.
        for angle in (pan, lift + elbow + wrist, pitch, roll):
            np.testing.assert_allclose(angle, angle[0], atol=1e-4)
        radius = 0.425 * np.cos(lift) + 0.3922 * np.cos(lift + elbow)
        height = -0.425 * np.sin(lift) - 0.3922 * np.sin(lift + elbow)
        np.testing.assert_allclose(radius, radius[0], atol=4e-5)
        np.testing.assert_allclose(height - height[0], np.linspace(0, displacement, len(height)), atol=4e-5)

    grid, speeds = solve(compat, solver)
    assert np.all(speeds[1:-1] > 0)
    limits = [
        vegam.constraint.JointVelocity(np.full(6, VELOCITY), scale=lambda s: float(scale(s))),
        vegam.constraint.JointAcceleration(np.full(6, ACCELERATION), scale=lambda s: float(scale(s))),
    ]
    native = compat.algorithm.TOPPRA(limits, path, gridpoints=grid)
    np.testing.assert_allclose(speeds, solve(compat, native)[1], rtol=0, atol=1e-10)


@pytest.mark.parametrize("output", OUTPUTS)
def test_trial_and_summary(output):
    rows = [trial("vegam", case, output, 81) for case in CASES]
    for r in rows:
        assert r["solving_ms"] == pytest.approx(r["parameterization_ms"] + r["construction_ms"])
        assert r["compute_ms"] == pytest.approx(r["preprocessing_ms"] + r["solving_ms"] + r["postprocessing_ms"])
        assert r["samples"] == len(sample_times(r["duration_s"]))
    assert len(aggregate(rows, per_path=True)) == len(CASES)
    (pooled,) = aggregate(rows, per_path=False)
    assert pooled["compute_ms"] == np.median([r["compute_ms"] for r in rows])
