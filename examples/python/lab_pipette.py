"""Lab transport, pipette transfer: carry a pipette full of water from one
beaker to another without shaking a drop off its tip.

The same blended path is timed twice: with joint limits only, and with a
limit on the jerk of the glass nozzle tip, 0.5 m below the flange
(ToolJerkNorm). The tip limit takes a callback that gives the tip's jerk from
the joint motion: here, from a RobotModel whose tool frame is the tip.

    python examples/python/lab_pipette.py
"""

import numpy as np

import vegam
from common import RobotModel, load_data, sample
from vegam import constraint

data = load_data("lab_pipette")
tip = RobotModel(data["robot"])  # base to the nozzle tip

# Straight lines between the waypoints, with corners rounded within 0.05 rad.
path = vegam.BlendedPath(data["waypoints"], 0.05)

# UR5 joint limits of the demos.
velocity = [3.15, 3.15, 3.15, 3.2, 3.2, 3.2]
acceleration = [8, 8, 10, 15, 15, 15]
jerk = [80, 80, 100, 150, 150, 150]
TIP_JERK = 12.0  # m/s^3
TICK = 0.004  # s, round the duration up to whole controller ticks

print(f"{'':22s} {'time [s]':>9s} {'tip jerk [m/s3]':>16s} {'tip acc [m/s2]':>16s}")
for limit_tip in (False, True):
    limits = [
        constraint.JointVelocity(velocity),
        constraint.JointAcceleration(acceleration),
        constraint.JointJerk(jerk),
    ]
    if limit_tip:
        limits.append(constraint.ToolJerkNorm(tip.tool_jerk, TIP_JERK))

    result = vegam.plan(path, limits, cycle_time=TICK, raise_errors=True)

    # Check the tip on the 4 ms samples the controller would get.
    s = sample(result.trajectory, TICK)
    states = [tip.tool_state(*x) for x in zip(s.q, s.qd, s.qdd, s.qddd)]
    peak_jerk = max(np.linalg.norm(j) for _, _, _, j in states)
    peak_acceleration = max(np.linalg.norm(a) for _, _, a, _ in states)
    label = "tip jerk <= 12 m/s3" if limit_tip else "joint limits only"
    print(f"{label:22s} {result.trajectory.duration:9.3f} {peak_jerk:16.1f} {peak_acceleration:16.2f}")
