"""Two-robot sync: two UR5s carry one rigid panel, 0.8 m between their
grippers, through six panel poses. Arm B is limited to 80 % of arm A's joint
speed, acceleration and jerk. The panel tolerates a few millimetres of change
in the distance between the grippers, so the two arms must move in step.

Four ways to time the same two joint paths:

- coupled: one 12-joint blended path (arm A's joints, then arm B's) with both
  arms' limits. One path position drives both arms, so they stay in step
  everywhere.
- step synced: each segment between two panel poses is planned for each arm;
  the faster arm is stretched to the slower one's time (plan(duration=...)),
  so both arms reach every panel pose together, but not in step in between.
- end synced: each arm's whole path is planned, the faster one stretched to
  the slower one's time: they start and stop together, and nothing else.
- independent: each arm as fast as it can go.

    python examples/python/two_robot_sync.py
"""

import numpy as np

import vegam
from common import RobotModel, load_data
from vegam import constraint

VELOCITY = np.array([3.15, 3.15, 3.15, 3.2, 3.2, 3.2])
ACCELERATION = np.array([8, 8, 10, 15, 15, 15])
JERK = np.array([80, 80, 100, 150, 150, 150])
ARM_B_SPEED = 0.8  # of arm A's limits
BLEND = 0.05  # rad
TICK = 0.004  # s, controller period

data = load_data("two_robot_sync")
robot_a, robot_b = RobotModel(data["robot_a"]), RobotModel(data["robot_b"])  # world to gripper
grip_span = data["grip_span"]
waypoints_a, waypoints_b = np.array(data["waypoints_a"]), np.array(data["waypoints_b"])
sync = data["sync"]  # waypoint index of each panel pose


def joint_limits(scale):
    """Joint velocity, acceleration and jerk limits; scale 1 for arm A, ARM_B_SPEED for arm B."""
    return [
        constraint.JointVelocity(scale * VELOCITY),
        constraint.JointAcceleration(scale * ACCELERATION),
        constraint.JointJerk(scale * JERK),
    ]


def coupled_limits():
    """Both arms' limits stacked into 12 joints."""
    return [
        constraint.JointVelocity(np.concatenate([VELOCITY, ARM_B_SPEED * VELOCITY])),
        constraint.JointAcceleration(np.concatenate([ACCELERATION, ARM_B_SPEED * ACCELERATION])),
        constraint.JointJerk(np.concatenate([JERK, ARM_B_SPEED * JERK])),
    ]


class Plan:
    """A trajectory through the waypoints, time optimal or stretched to ``duration``."""

    def __init__(self, waypoints, blend, limits, duration=None):
        path = vegam.BlendedPath(waypoints, blend)
        self.waypoint_positions = path.waypoint_positions  # path position of each waypoint
        self.trajectory = vegam.plan(path, limits, duration=duration, cycle_time=TICK, raise_errors=True).trajectory
        self.duration = self.trajectory.duration

    def time_at(self, i):
        """Time at which the arm reaches waypoint i."""
        return self.trajectory.time_at_path_position(self.waypoint_positions[i])

    def arm(self, first=0):
        """Joint positions [first, first + 6) at time t, held at the end once done."""
        return lambda t: self.trajectory(min(t, self.duration), 0)[first : first + 6]


def plan_together(a, b, blend):
    """Plans both arms and stretches the faster one to the slower one's time."""
    pa, pb = Plan(a, blend, joint_limits(1)), Plan(b, blend, joint_limits(ARM_B_SPEED))
    duration = max(pa.duration, pb.duration)
    if pa.duration < duration - 1e-4:
        pa = Plan(a, blend, joint_limits(1), duration)
    if pb.duration < duration - 1e-4:
        pb = Plan(b, blend, joint_limits(ARM_B_SPEED), duration)
    return pa, pb


def span_error(a, b, duration):
    """Largest change of the distance between the grippers [m], every 8 ms."""
    error = 0.0
    for t in np.minimum(duration, 0.008 * np.arange(int(np.ceil(duration / 0.008)) + 1)):
        span = np.linalg.norm(robot_a.tool_pose(a(t))[1] - robot_b.tool_pose(b(t))[1])
        error = max(error, abs(span - grip_span))
    return error


reports = {}  # name: arm A time, arm B time, span error, largest time between the arms at a panel pose

# Coupled: one path in 12 joints.
coupled = Plan(np.hstack([waypoints_a, waypoints_b]), BLEND, coupled_limits())
reports["coupled"] = (
    coupled.duration,
    coupled.duration,
    span_error(coupled.arm(0), coupled.arm(6), coupled.duration),
    0,
)

# Step synced: segment by segment, a tighter blend inside each segment.
times_a = times_b = error = 0.0
print("step synced segments, arm A / arm B time optimal [s]:", end="")
for first, last in zip(sync[:-1], sync[1:]):
    a, b = waypoints_a[first : last + 1], waypoints_b[first : last + 1]
    blend = min(BLEND, 0.03)
    print(
        f"  {Plan(a, blend, joint_limits(1)).duration:.3f} / {Plan(b, blend, joint_limits(ARM_B_SPEED)).duration:.3f}",
        end="",
    )
    pa, pb = plan_together(a, b, blend)
    times_a, times_b = times_a + pa.duration, times_b + pb.duration
    error = max(error, span_error(pa.arm(), pb.arm(), pa.duration))
print("\n")
reports["step synced"] = (times_a, times_b, error, 0)

# End synced and independent: whole paths.
for name in ("end synced", "independent"):
    if name == "end synced":
        pa, pb = plan_together(waypoints_a, waypoints_b, BLEND)
    else:
        pa, pb = Plan(waypoints_a, BLEND, joint_limits(1)), Plan(waypoints_b, BLEND, joint_limits(ARM_B_SPEED))
    skew = max(abs(pa.time_at(i) - pb.time_at(i)) for i in sync)
    reports[name] = (pa.duration, pb.duration, span_error(pa.arm(), pb.arm(), max(pa.duration, pb.duration)), skew)

header = ("time [s]", "arm A [s]", "arm B [s]", "arrival gap [ms]", "span error [mm]", "pose skew [ms]")
print(f"{'':12s} {header[0]:>9s} {header[1]:>10s} {header[2]:>10s} {header[3]:>17s} {header[4]:>16s} {header[5]:>15s}")
for name, (ta, tb, error, skew) in reports.items():
    gap, error = 1000 * abs(ta - tb), 1000 * error
    print(f"{name:12s} {max(ta, tb):9.3f} {ta:10.3f} {tb:10.3f} {gap:17.0f} {error:16.2f} {1000 * skew:15.0f}")
