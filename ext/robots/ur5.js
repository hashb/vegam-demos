// UR5 dynamics for vegam.RobotModel.fromChain: the ROS-Industrial UR5 URDF
// (ur_description, as in VAMP's resources/ur5/ur5.urdf, which the demos use
// for kinematics), from base_link to tool0.
//
// Approximate: link masses and centres of mass are the ROS-Industrial ones.
// Its wrist inertias come from cylinders of radius 0.6 m, ten times too wide,
// so they are recomputed here for 0.06 m (same mass and length). The UR5 has
// no published inertia data; good enough for demos, not for control.

const cylinder = (m, r, h) => [m * (3 * r * r + h * h) / 12, 0, 0, m * (3 * r * r + h * h) / 12, 0, m * r * r / 2];
const HALF_PI = Math.PI / 2;

export const UR5_CHAIN = [
  {
    name: 'shoulder_pan_joint', xyz: [0, 0, 0.089159], rpy: [0, 0, 0], axis: [0, 0, 1],
    inertial: { mass: 3.7, xyz: [0, 0, 0], inertia: [0.010267495893, 0, 0, 0.010267495893, 0, 0.00666] },
  },
  {
    name: 'shoulder_lift_joint', xyz: [0, 0.13585, 0], rpy: [0, HALF_PI, 0], axis: [0, 1, 0],
    inertial: { mass: 8.393, xyz: [0, 0, 0.28], inertia: [0.22689067591, 0, 0, 0.22689067591, 0, 0.0151074] },
  },
  {
    name: 'elbow_joint', xyz: [0, -0.1197, 0.425], rpy: [0, 0, 0], axis: [0, 1, 0],
    inertial: { mass: 2.275, xyz: [0, 0, 0.25], inertia: [0.049443313556, 0, 0, 0.049443313556, 0, 0.004095] },
  },
  {
    name: 'wrist_1_joint', xyz: [0, 0, 0.39225], rpy: [0, HALF_PI, 0], axis: [0, 1, 0],
    inertial: { mass: 1.219, xyz: [0, 0, 0], inertia: cylinder(1.219, 0.06, 0.12) },
  },
  {
    name: 'wrist_2_joint', xyz: [0, 0.093, 0], rpy: [0, 0, 0], axis: [0, 0, 1],
    inertial: { mass: 1.219, xyz: [0, 0, 0], inertia: cylinder(1.219, 0.06, 0.12) },
  },
  {
    name: 'wrist_3_joint', xyz: [0, 0, 0.09465], rpy: [0, 0, 0], axis: [0, 1, 0],
    inertial: { mass: 0.1879, xyz: [0, 0, 0], inertia: cylinder(0.1879, 0.06, 0.12) },
  },
  // Flange: z points out of the tool flange.
  { name: 'tool0', type: 'fixed', xyz: [0, 0.0823, 0], rpy: [-HALF_PI, 0, 0] },
];

// Rated joint torques [N m] (UR5 and UR5e: size 3 joints at the base,
// shoulder and elbow, size 1 at the wrists).
export const UR5_TORQUE_LIMITS = [150, 150, 150, 28, 28, 28];
