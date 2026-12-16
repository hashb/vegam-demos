"""Random bin picking: one pick-and-place cycle of a UR5 with a suction cup,
planned as a single blended path whose limits change along it.

    depart (straight up, carrying) -> transfer (carrying) -> release on the
    fly over the target tote -> return (empty) -> approach (straight down)

The robot only stops at the next grasp. Each limit that applies to part of
the path is a vegam constraint with a ``scale(s)`` that switches it off
elsewhere (a large factor):

- carrying: joint jerk at half the limit, TCP speed, acceleration and jerk;
- straight moves at the totes: TCP speed;
- around the release: a lower TCP speed so the item drops where planned.

The same path is timed with TOPPRA3 (jerk limited) and TOPPRA (second order:
no jerk limits).

    python examples/python/bin_picking.py
"""

import numpy as np

import vegam
from common import RobotModel, load_data, sample, zone_scale
from vegam import constraint

data = load_data("bin_picking")
tcp = RobotModel(data["robot"])  # base to the suction cup
segments = data["segments"]  # segment i: waypoint i to i + 1
release = data["release"]

path = vegam.BlendedPath(data["waypoints"], 0.15)
sw = path.waypoint_positions  # path position of each waypoint
start, end = sw[0], sw[-1]
OFF = 100  # the factor that switches a limit off

# Zones (s0, s1, factor) along the path from the segment labels.
carry = [(sw[i], sw[i + 1], 1) for i, seg in enumerate(segments) if seg["carry"]]
carry_jerk = [(a, b, 0.5) for a, b, _ in carry]
speed = [(a, b, 1.0) for a, b, _ in carry]  # m/s while carrying
speed += [(sw[i], sw[i + 1], 0.4) for i, seg in enumerate(segments) if seg["linear"]]  # straight moves
before = min(0.12, 0.5 * (sw[release] - sw[release - 1]))
after = min(0.12, 0.5 * (sw[release + 1] - sw[release]))
speed.append((sw[release] - before, sw[release] + after, 0.3))  # around the release

velocity = [3.15, 3.15, 3.15, 3.2, 3.2, 3.2]
acceleration = [8, 8, 10, 15, 15, 15]
jerk = [80, 80, 100, 150, 150, 150]

print(f"{'solver':9s} {'time [s]':>9s} {'release [s]':>12s} {'carry acc [m/s2]':>20s} {'carry jerk [m/s3]':>20s}")
for jerk_limited in (True, False):
    # Limits given as 1 and scaled along the path take their value from the zones.
    limits = [
        constraint.JointVelocity(velocity),
        constraint.JointAcceleration(acceleration),
        constraint.ToolVelocityNorm(tcp.tool_velocity, 1.0, scale=zone_scale(speed, start, end, OFF)),
        constraint.ToolAccelerationNorm(tcp.tool_acceleration, 4.0, scale=zone_scale(carry, start, end, OFF)),
    ]
    if jerk_limited:
        limits.append(constraint.JointJerk(jerk, scale=zone_scale(carry_jerk, start, end, 1)))
        limits.append(constraint.ToolJerkNorm(tcp.tool_jerk, 40.0, scale=zone_scale(carry, start, end, OFF)))
    result = vegam.plan(path, limits, algorithm="toppra3" if jerk_limited else "toppra", raise_errors=True)
    trajectory = result.trajectory

    # Peak TCP acceleration and jerk while carrying, on 4 ms samples.
    s = sample(trajectory, 0.004)
    held = s.s <= sw[release]
    states = [tcp.tool_state(*x) for x in zip(s.q[held], s.qd[held], s.qdd[held], s.qddd[held])]
    peak_acceleration = max(np.linalg.norm(a) for _, _, a, _ in states)
    peak_jerk = max(np.linalg.norm(j) for _, _, _, j in states)
    print(
        f"{'TOPPRA3' if jerk_limited else 'TOPPRA':9s} {trajectory.duration:9.3f} "
        f"{trajectory.time_at_path_position(sw[release]):12.3f} {peak_acceleration:20.2f} {peak_jerk:20.1f}"
    )
