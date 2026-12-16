"""Adhesive dispensing: a KUKA KR 210 lays a bead of urethane around the edge of
a windshield. The pump delivers a constant flow sized for a nozzle speed of
300 mm/s, so the bead is even only where the nozzle moves at that speed:
slower and the bead swells, faster and it thins.

The path is a cubic spline through the joint waypoints of the bead, at their
arc length along it. Two ways to time it:

- tool limits: the nozzle speed is capped at the bead speed
  (ToolVelocityNorm) with limits on its acceleration and jerk, on top of the
  joint limits. TOPPRA3 then holds the nozzle at 300 mm/s everywhere the
  joints allow.
- joints only: joint limits alone, then slowed down uniformly (a speed
  override) to the same cycle time, so both dispense the same volume.

The bead is measured in 5 mm pieces: the volume dispensed while the nozzle
crosses each piece, relative to an ideal bead. "even bead" is the share of
pieces within 10 % of it.

    python examples/python/adhesive_dispensing.py
"""

import numpy as np

import vegam
from common import RobotModel, load_data, sample
from vegam import constraint

BEAD_SPEED = 0.3  # m/s, the nozzle speed the pump flow is sized for
VELOCITY = np.radians([123, 115, 112, 179, 172, 219])  # KR 210 data sheet
ACCELERATION = [3, 3, 3.5, 6, 6, 8]
JERK = [25, 25, 30, 50, 50, 60]

data = load_data("adhesive_dispensing")
nozzle = RobotModel(data["robot"])  # base to the nozzle tip, x along the nozzle
# The bead is laid where the nozzle axis meets the glass, nozzle_gap beyond the tip.
gap = data["nozzle_gap"]
contact = RobotModel(data["robot"] + [{"type": "fixed", "xyz": [gap, 0, 0]}])
waypoints = np.array(data["waypoints"])
path = vegam.SplineInterpolator(waypoints, data["positions"], "not-a-knot")


def even_bead(t, s, duration):
    """Fraction of 5 mm pieces of bead whose volume is within 10 % of the ideal
    bead, with the run (bead laid s at time t) slowed down to duration seconds."""
    t = t * duration / t[-1]
    n = int(np.ceil(s[-1] / 0.005))
    # Time at which the nozzle has laid each piece, and the time spent on it
    # over the time at the bead speed.
    ends = np.interp(s[-1] * np.arange(n + 1) / n, s, t)
    ratio = BEAD_SPEED * np.diff(ends) / (s[-1] / n)
    return np.mean(np.abs(ratio - 1) <= 0.10)


runs = {}
for name, tool_limits in (("tool limits", True), ("joints only", False)):
    limits = [
        constraint.JointVelocity(VELOCITY),
        constraint.JointAcceleration(ACCELERATION),
        constraint.JointJerk(JERK),
    ]
    if tool_limits:
        limits += [
            constraint.ToolVelocityNorm(nozzle.tool_velocity, BEAD_SPEED),
            constraint.ToolAccelerationNorm(nozzle.tool_acceleration, 1.8),
            constraint.ToolJerkNorm(nozzle.tool_jerk, 18.0),
        ]
    trajectory = vegam.plan(
        path, limits, algorithm="toppra3", intervals=6 * len(waypoints), raise_errors=True
    ).trajectory

    # Every 4 ms: bead laid so far, nozzle speed, and tilt of the nozzle from vertical.
    smp = sample(trajectory, 0.004)
    tip = np.array([nozzle.tool_pose(q)[1] for q in smp.q])
    bead = np.array([contact.tool_pose(q)[1] for q in smp.q])
    s = np.concatenate([[0], np.cumsum(np.linalg.norm(np.diff(bead, axis=0), axis=1))])
    speed = max(np.linalg.norm(nozzle.tool_velocity(q, qd)) for q, qd in zip(smp.q, smp.qd))
    tilt = np.degrees(np.arccos(np.minimum(1, (tip[:, 2] - bead[:, 2]) / gap))).max()
    runs[name] = (trajectory.duration, smp.t, s, speed, tilt)

duration = max(r[0] for r in runs.values())  # both run in the same time
print(f"bead length {runs['tool limits'][2][-1]:.3f} m, {len(waypoints)} waypoints\n")
header = ("planned [s]", "run [s]", "even bead [%]", "peak speed [mm/s]", "max tilt [deg]")
print(f"{'':12s} {header[0]:>12s} {header[1]:>9s} {header[2]:>15s} {header[3]:>18s} {header[4]:>15s}")
for name, (planned, t, s, speed, tilt) in runs.items():
    even, speed = 100 * even_bead(t, s, duration), 1000 * speed * planned / duration
    print(f"{name:12s} {planned:12.3f} {duration:9.3f} {even:15.1f} {speed:18.1f} {tilt:15.1f}")
