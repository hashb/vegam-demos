"""Motion-control filming: a UR5 carries a camera around a cup of milk for a
slow-motion shot. A strawberry is dropped into the milk, and the camera must
pass the hero pose exactly when it splashes, 0.95 s after the cue, while
keeping the splash sharp.

The camera move is one cubic spline. Three plans of it:

- fastest: as fast as the limits allow. Besides the joint limits: the camera's
  jerk (ToolJerkNorm), its angular velocity and acceleration (ToolVelocity and
  ToolAcceleration with callbacks for the camera's rotation), and the speed of
  the splash across the image, 430 px/s (ImageVelocity, in common.py).
- timed: the same limits, stretched with vegam's ``duration`` option so the
  camera reaches the hero pose at the cue time. vegam slows a plan down
  uniformly, so the hero pose moves in proportion to the duration.
- joints only: joint limits alone, for comparison.

    python examples/python/motion_control_filming.py
"""

import numpy as np

import vegam
from common import ImageVelocity, PinholeCamera, RobotModel, load_data, sample
from vegam import constraint

VELOCITY = [3.15, 3.15, 3.15, 3.2, 3.2, 3.2]
ACCELERATION = [12, 12, 14, 20, 20, 20]
JERK = [120, 120, 140, 200, 200, 200]
CAMERA_JERK = 24.0  # m/s^3
ANGULAR_SPEED = 1.8  # rad/s about each camera axis
ANGULAR_ACCELERATION = 7.0  # rad/s^2 about each camera axis
PIXEL_SPEED = 430.0  # px/s
CUE = 0.95  # s, from the start of the move to the splash
FALL_TIME = np.sqrt(2 * 0.31 / 9.81)  # s, the strawberry falls 0.31 m

data = load_data("motion_control_filming")
robot = RobotModel(data["robot"])  # base to the camera: z along the optical axis
intrinsics = data["intrinsics"]
camera = PinholeCamera(robot, intrinsics["fx"], intrinsics["fy"], intrinsics["cx"], intrinsics["cy"])
points = np.array(data["points"])  # the splash and the rim of the cup, world frame
hero = data["hero"]  # path position of the hero pose
positions = data["positions"]
path = vegam.SplineInterpolator(data["waypoints"], positions, "not-a-knot")

joints = [constraint.JointVelocity(VELOCITY), constraint.JointAcceleration(ACCELERATION), constraint.JointJerk(JERK)]
shot = joints + [
    constraint.ToolJerkNorm(robot.tool_jerk, CAMERA_JERK),
    constraint.ToolVelocity(robot.angular_velocity, [ANGULAR_SPEED] * 3),
    constraint.ToolAcceleration(robot.angular_acceleration, [ANGULAR_ACCELERATION] * 3),
    ImageVelocity(camera, points, PIXEL_SPEED),
]


def plan(limits, duration=None):
    return vegam.plan(path, limits, algorithm="toppra3", gridpoints=positions, duration=duration, raise_errors=True)


fastest = plan(shot).trajectory
duration = fastest.duration * max(CUE, FALL_TIME) / fastest.time_at_path_position(hero)
plans = {"timed": plan(shot, duration).trajectory, "fastest": fastest, "joints only": plan(joints).trajectory}

print(
    f"{'':12s} {'time [s]':>9s} {'hero pose [s]':>15s} {'drop at [s]':>13s} "
    f"{'image speed [px/s]':>18s} {'camera jerk [m/s3]':>18s}"
)
for name, trajectory in plans.items():
    s = sample(trajectory, 0.004)
    image = np.max(camera.pixel_speed(s.q, s.qd, points))
    jerk = max(np.linalg.norm(robot.tool_jerk(*x)) for x in zip(s.q, s.qd, s.qdd, s.qddd))
    at_hero = trajectory.time_at_path_position(hero)
    print(
        f"{name:12s} {trajectory.duration:9.3f} {at_hero:15.3f} {at_hero - FALL_TIME:13.3f} {image:18.1f} {jerk:18.1f}"
    )
print(f"\nThe strawberry falls for {FALL_TIME:.3f} s: it is dropped that long before the camera reaches the hero pose.")
