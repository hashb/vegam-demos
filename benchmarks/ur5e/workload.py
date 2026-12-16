"""Fixed, continuous UR5e transfers and a shared joint-limit schedule."""

import numpy as np

# Transfer end poses: shoulder pan, planar reach, height above shoulder,
# wrist roll (radians and metres). End legs move vertically at fixed orientation.
CASES = {
    "short": ((-0.4, 0.43, 0.24, 0.1), (0.45, 0.54, 0.23, 0.5)),
    "cross": ((-1.15, 0.48, 0.28, -0.5), (1.05, 0.37, 0.34, 0.75)),
    "reach": ((0.9, 0.32, 0.32, 1.0), (-0.6, 0.62, 0.24, -0.7)),
}
KNOTS = np.linspace(0, 1, 41)
VELOCITY = np.pi  # rad/s
ACCELERATION = 15.0  # rad/s²
CYCLE = 0.002  # seconds


def vertical(pose, dz):
    """UR5e elbow-up IK in the shoulder plane. Keep wrist pitch fixed."""
    pan, radius, height, roll = pose
    z = height + dz
    upper, fore = 0.425, 0.3922
    elbow = np.arccos((radius**2 + z**2 - upper**2 - fore**2) / (2 * upper * fore))
    lift = -np.arctan2(z, radius) - np.arctan2(fore * np.sin(elbow), upper + fore * np.cos(elbow))
    one = np.ones_like(z)
    return np.column_stack((pan * one, lift, elbow, -np.pi / 2 - lift - elbow, -np.pi / 2 * one, roll * one))


def ramp(s, center):
    """Integral of a smoothstep across a 10% blend window."""
    t = np.clip((s - center + 0.05) / 0.1, 0, 1)
    return 0.1 * (t**3 - 0.5 * t**4) + np.maximum(s - center - 0.05, 0)


def waypoints(case):
    start, end = CASES[case]
    first, last = ramp(KNOTS, 0.25), ramp(KNOTS, 0.75)
    approach = vertical(start, 0.15 * (1 - 4 * (KNOTS - first)))
    depart = vertical(end, 0.15 * 4 * last)
    transfer = (2 * (first - last))[:, None]
    return approach + transfer * (depart[0] - approach[-1]) + (depart - depart[0])


def scale(s):
    t = np.clip((np.minimum(s, 1 - s) - 0.2) / 0.1, 0, 1)
    return 0.3 + 0.7 * t**2 * (3 - 2 * t)


def coefficients(path, grid):
    """Divide both joint inequalities by the local scale before interpolation."""
    fraction = scale(grid)[:, None]
    a = path(grid, 1) / fraction
    b = path(grid, 2) / fraction
    # x = (ds/dt)^2. The most restrictive joint gives the upper bound.
    xmax = (VELOCITY / np.max(np.abs(a), axis=1)) ** 2
    return a, b, xmax


def sample_times(duration):
    """One global 2 ms clock and the exact endpoint, included once."""
    if not np.isfinite(duration) or duration <= 0:
        raise ValueError(f"Expected a finite positive duration, got {duration}")
    ticks = np.arange(int(duration / CYCLE) + 1) * CYCLE
    if duration - ticks[-1] > 4 * np.spacing(duration):
        return np.append(ticks, duration)
    ticks[-1] = duration
    return ticks
