"""Helpers shared by the Python examples.

- ``load_data``: a demo's joint path and robot from ``../data/<name>.json``.
- ``checked``: a ``vegam.plan`` result, raising if planning failed.
- ``RobotModel``: a serial robot from the demos' chain format, with the tool
  point's position, velocity, acceleration and jerk (for vegam's tool
  constraints) and recursive Newton-Euler inverse dynamics (for its torque
  constraints). Plain numpy: vegam has no robot model of its own and takes
  these as callbacks, so any library (Pinocchio, for example) works too.
- ``JointTorque``: vegam's joint torque limit, with the dynamics of many
  points in one call (much faster with the numpy model).
- ``PinholeCamera`` and ``ImageVelocity``: a camera on the robot and a limit on
  the speed of points across its image (motion blur).
- ``piecewise_linear`` and ``zone_scale``: limits that change along the path.
- ``sample``: a trajectory sampled at a fixed period.
"""

import bisect
import json
from pathlib import Path

import numpy as np

from vegam import constraint

DATA = Path(__file__).resolve().parent.parent / "data"


def load_data(name):
    """The data file of a demo, written by ../export_paths.mjs."""
    return json.loads((DATA / f"{name}.json").read_text())


def checked(result):
    """``result`` of ``vegam.plan``, which reports failures as a status: raise if it failed."""
    if not result.ok:
        raise RuntimeError(f"{result.status.name}: {result.data.message}")
    return result


# ---------------------------------------------------------------------------
# Rotations, rigid transforms and inertias.


def rpy_matrix(rpy):
    """URDF roll, pitch, yaw: R = Rz(yaw) Ry(pitch) Rx(roll)."""
    r, p, y = rpy
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    return np.array(
        [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ]
    )


def skew(a):
    return np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])


_I, _J = [1, 2, 0], [2, 0, 1]
_EYE = np.eye(3)


def _cross(a, b):
    """a x b along the last axis of two arrays (broadcast; faster than np.cross for small arrays)."""
    return a[..., _I] * b[..., _J] - a[..., _J] * b[..., _I]


class Inertia:
    """Mass m, first moment h = m c and rotational inertia Io about the frame origin."""

    def __init__(self, m=0.0, h=None, Io=None):
        self.m, self.h, self.Io = m, np.zeros(3) if h is None else h, np.zeros((3, 3)) if Io is None else Io

    @classmethod
    def from_com(cls, mass, com, inertia, R=_EYE):
        """From a URDF <inertial>: the inertia tensor about the centre of mass `com`, in axes rotated by R."""
        com = np.asarray(com, float)
        Ic = np.asarray(inertia, float)
        if Ic.shape == (3,):  # ixx iyy izz
            Ic = np.diag(Ic)
        elif Ic.shape == (6,):  # ixx ixy ixz iyy iyz izz
            Ic = np.array([[Ic[0], Ic[1], Ic[2]], [Ic[1], Ic[3], Ic[4]], [Ic[2], Ic[4], Ic[5]]])
        Io = R @ Ic @ R.T + mass * (com @ com * np.eye(3) - np.outer(com, com))
        return cls(mass, mass * com, Io)

    def transformed(self, R, p):
        """The same body seen from a parent frame, x_parent = R x + p."""
        c = self.h / self.m if self.m > 0 else np.zeros(3)
        Ic = self.Io - self.m * (c @ c * np.eye(3) - np.outer(c, c))
        cp = R @ c + p
        return Inertia(self.m, self.m * cp, R @ Ic @ R.T + self.m * (cp @ cp * np.eye(3) - np.outer(cp, cp)))

    def __add__(self, o):
        return Inertia(self.m + o.m, self.h + o.h, self.Io + o.Io)

    def wrench(self, w, wd, a):
        """Force and moment about the origin that give the frame angular velocity w,
        angular acceleration wd and origin acceleration a (all in this frame; one
        sample of shape (3,) or n samples of shape (n, 3))."""
        f = self.m * a + _cross(wd, self.h) + _cross(w, _cross(w, self.h))
        n = wd @ self.Io.T + _cross(w, w @ self.Io.T) + _cross(self.h, a)
        return f, n


class RobotModel:
    """A serial robot: URDF joint origins, axes and link inertials.

    ``chain`` lists the joints from the base, as the demos' RobotModel.fromChain:
    ``{"type": "revolute" | "prismatic" | "fixed", "xyz", "rpy", "axis", "inertial"}``.
    Fixed joints are lumped into the body before them. The tool frame is the
    frame after the last joint (for example the TCP or a camera).
    """

    def __init__(self, chain):
        self.bodies = []  # per moving joint: [type, R, p (origin in the previous body), axis, inertia]
        R, p = np.eye(3), np.zeros(3)  # fixed transforms since the last moving joint
        for j in chain:
            kind = j.get("type", "revolute" if "axis" in j else "fixed")
            Rj, pj = rpy_matrix(j.get("rpy", [0, 0, 0])), np.asarray(j.get("xyz", [0, 0, 0]), float)
            inertial = j.get("inertial")
            link = None
            if inertial:
                link = Inertia.from_com(
                    inertial.get("mass", 0.0),
                    inertial.get("xyz", [0, 0, 0]),
                    inertial.get("inertia", np.zeros(6)),
                    rpy_matrix(inertial.get("rpy", [0, 0, 0])),
                )
            if kind == "fixed":
                p, R = R @ pj + p, R @ Rj
                if link and self.bodies:
                    self.bodies[-1][4] = self.bodies[-1][4] + link.transformed(R, p)
                continue
            axis = np.asarray(j["axis"], float)
            self.bodies.append([kind, R @ Rj, R @ pj + p, axis / np.linalg.norm(axis), link or Inertia()])
            R, p = np.eye(3), np.zeros(3)
        self.tool = (R, p)
        # Joint transforms, all joints at once: rotation R0 + sin(q) R1 + (1 - cos(q)) R2
        # (Rodrigues' formula for revolute joints) and origin p0 + q p1 (prismatic joints).
        revolute = np.array([b[0] == "revolute" for b in self.bodies], dtype=float)[:, None, None]
        K = np.array([skew(b[3]) for b in self.bodies]).reshape(-1, 3, 3)
        R0 = np.array([b[1] for b in self.bodies]).reshape(-1, 3, 3)
        self._R = (R0, revolute * R0 @ K, revolute * R0 @ K @ K)
        self._p = (
            np.array([b[2] for b in self.bodies]).reshape(-1, 3),
            (1 - revolute[:, :, 0]) * np.einsum("nij,nj->ni", R0, np.array([b[3] for b in self.bodies]).reshape(-1, 3)),
        )
        self._z = np.einsum("nij,nj->ni", R0, np.array([b[3] for b in self.bodies]).reshape(-1, 3))
        # The same as 4 x 4 transforms, T0 + sin(q) T1 + (1 - cos(q)) T2 + q T3, for the kinematics.
        self._T = np.zeros((4, self.dof, 4, 4))
        self._T[0, :, 3, 3] = 1
        for k, part in enumerate(self._R):
            self._T[k, :, :3, :3] = part
        self._T[0, :, :3, 3], self._T[3, :, :3, 3] = self._p
        self._T_tool = np.eye(4)
        self._T_tool[:3, :3], self._T_tool[:3, 3] = self.tool
        self._cache = {}
        self._below = np.tril(np.ones((self.dof, self.dof)), -1)
        self._diag = np.arange(self.dof)
        self.payload = Inertia()
        self._inertias = None
        self.gravity = np.array([0, 0, -9.81])

    @property
    def dof(self):
        return len(self.bodies)

    def set_payload(self, mass, com, inertia):
        """A payload on the tool frame: mass, centre of mass and inertia about it (tool frame axes)."""
        self.payload = Inertia.from_com(mass, com, inertia)
        self._inertias = None

    def inertias(self):
        """Mass (dof,), first moment (dof, 3) and inertia (dof, 3, 3) of each body, the payload on the last."""
        if self._inertias is None:
            bodies = [b[4] for b in self.bodies]
            if self.payload.m > 0:
                bodies[-1] = bodies[-1] + self.payload.transformed(*self.tool)
            self._inertias = (
                np.array([b.m for b in bodies]),
                np.array([b.h for b in bodies]),
                np.array([b.Io for b in bodies]),
            )
        return self._inertias

    # -- Kinematics -------------------------------------------------------------

    def _joints(self, q):
        """Rotation (dof, 3, 3) and origin (dof, 3) of each joint's frame in the previous one."""
        q = np.asarray(q, dtype=float)
        R0, R1, R2 = self._R
        s, c = np.sin(q)[:, None, None], np.cos(q)[:, None, None]
        return R0 + s * R1 + (1 - c) * R2, self._p[0] + q[:, None] * self._p[1]

    def _world(self, q):
        """Rotation and origin of each joint's frame in the world, and of the tool frame."""
        q = np.asarray(q, dtype=float)
        T0, T1, T2, T3 = self._T
        T = T0 + np.sin(q)[:, None, None] * T1 + (1 - np.cos(q))[:, None, None] * T2 + q[:, None, None] * T3
        world = [T[0]]
        for Ti in T[1:]:
            world.append(world[-1] @ Ti)
        W, tool = np.array(world), world[-1] @ self._T_tool
        return W[:, :3, :3], W[:, :3, 3], tool[:3, :3], tool[:3, 3]

    def tool_pose(self, q):
        """Rotation and origin of the tool frame in the world frame."""
        return self._world(q)[2:]

    def frames(self, q):
        """World joint axes z (dof, 3), the tool point's velocity per unit joint
        velocity u_k = z_k x (p - o_k) (dof, 3), and the tool rotation and origin.

        vegam evaluates each tool constraint at the same poses (the gridpoints,
        then the samples of its limit check), so the results for up to 100000
        poses are kept (about 50 MB)."""
        q = np.asarray(q, dtype=float)
        key = q.tobytes()
        frames = self._cache.get(key)
        if frames is None:
            if self._p[1].any():
                raise NotImplementedError("tool kinematics: revolute joints only")
            Rw, origins, R, p = self._world(q)
            # Joint k turns about its axis z_k through o_k; the axis is fixed in the frame before it.
            Z = np.concatenate([self._z[:1], np.einsum("nij,nj->ni", Rw[:-1], self._z[1:])])
            frames = np.vstack([Z, _cross(Z, p - origins), R, p])  # one array: less memory per pose
            if len(self._cache) >= 100000:
                self._cache.clear()
            self._cache[key] = frames
        n = self.dof
        return frames[:n], frames[n : 2 * n], frames[2 * n : 2 * n + 3], frames[-1]

    def tool_state(self, q, qd, qdd=None, qddd=None, tool_axes=False, order=3):
        """Position, velocity, acceleration and jerk of the tool point (up to ``order``).

        In world axes, or with ``tool_axes`` in the tool frame's own axes (R^T v ...).

        Exact, from the derivatives of the tool point p(q) of a revolute chain:
        dp/dq_k = u_k = z_k x (p - o_k), and every joint a <= b rotates the
        axes and lever arms after it, so d2p/dq_a dq_b = z_a x u_b and
        d3p/dq_a dq_b dq_c = z_a x (z_b x u_c) for a <= b <= c. With x = qd,
        y = qdd and w = qddd:

            v = J x,  a = J y + H(x, x),  j = J w + 3 H(x, y) + T(x, x, x).
        """
        Z, U, R, p = self.frames(q)
        n = self.dof
        x = np.asarray(qd, dtype=float)
        y = np.zeros(n) if qdd is None else np.asarray(qdd, dtype=float)
        w = np.zeros(n) if qddd is None else np.asarray(qddd, dtype=float)
        v = x @ U
        a = j = np.zeros(3)
        if order >= 2:
            # H(x, x), grouped by the larger index c: (2 sum_{a<c} x_a z_a + x_c z_c) x u_c.
            xz = x[:, None] * Z
            Wx = np.cumsum(xz, axis=0) - xz  # sum over a < c of x_a z_a
            a = y @ U + x @ _cross(2 * Wx + xz, U)
        if order >= 3:
            yz = y[:, None] * Z
            Wy = np.cumsum(yz, axis=0) - yz
            j = w @ U + 3 * np.sum(_cross(y[:, None] * Wx + x[:, None] * Wy + x[:, None] * yz, U), axis=0)
            # T(x, x, x): sum over a <= b <= c of x_a x_b x_c z_a x (z_b x u_c), times
            # the number of distinct orderings of (a, b, c): 6, 3 or 1.
            V = _cross(Z[None, :, :], U[:, None, :])  # V[c, b] = z_b x u_c
            G = _cross((6 * Wx + 3 * xz)[None, :, :], V)  # for b < c
            inner = np.einsum("cb,b,cbk->ck", self._below, x, G)
            inner += _cross(3 * Wx + xz, V[self._diag, self._diag]) * x[:, None]  # b = c
            j = j + x @ inner
        if tool_axes:
            v, a, j = R.T @ v, R.T @ a, R.T @ j
        return p, v, a, j

    # Callbacks for vegam's tool constraints (world axes).
    def tool_velocity(self, q, qd):
        return self.tool_state(q, qd, order=1)[1]

    def tool_acceleration(self, q, qd, qdd):
        return self.tool_state(q, qd, qdd, order=2)[2]

    def tool_jerk(self, q, qd, qdd, qddd):
        return self.tool_state(q, qd, qdd, qddd)[3]

    # The same in the tool frame's axes, for limits along the tool's own x, y or z.
    def frame_velocity(self, q, qd):
        return self.tool_state(q, qd, tool_axes=True, order=1)[1]

    def frame_jerk(self, q, qd, qdd, qddd):
        return self.tool_state(q, qd, qdd, qddd, tool_axes=True)[3]

    # Rotation of the tool frame, in its own axes.
    def angular_velocity(self, q, qd):
        Z, _, R, _ = self.frames(q)
        return (np.asarray(qd) @ Z) @ R  # R^T w

    def angular_acceleration(self, q, qd, qdd):
        # d/dt (sum qd_k z_k) = sum qdd_k z_k + sum over a < b of qd_a qd_b z_a x z_b
        Z, _, R, _ = self.frames(q)
        qd = np.asarray(qd)
        before = np.cumsum(qd[:, None] * Z, axis=0) - qd[:, None] * Z  # sum over a < b of qd_a z_a
        return (np.asarray(qdd) @ Z + qd @ _cross(before, Z)) @ R

    def wrench_torque(self, q, force, moment):
        """Joint torques from a force and a moment on the tool frame origin (tool frame
        axes): J^T [R f; R m] with the Jacobian J at the tool point."""
        Z, U, R, _ = self.frames(q)
        return U @ (R @ force) + Z @ (R @ moment)

    def jacobian(self, q):
        """6 x dof Jacobian at the tool point in world axes: linear rows, then angular rows."""
        Z, U, _, _ = self.frames(q)
        return np.vstack([U.T, Z.T])

    # -- Dynamics ---------------------------------------------------------------

    # The dynamics take one sample, q of shape (dof,), or many at once, q of shape
    # (n, dof): numpy then does the work of all the samples in each step.

    def _motions(self, q, qd, qdd):
        """Per body: rotation (n, 3, 3) and origin (n, 3) in the parent body, angular
        velocity, angular acceleration and origin acceleration minus gravity (n, 3),
        in body axes, for n samples."""
        R0, R1, R2 = self._R
        Rs = R0 + np.sin(q)[..., None, None] * R1 + (1 - np.cos(q))[..., None, None] * R2
        ps = self._p[0] + q[..., None] * self._p[1]
        w, wd, a = np.zeros((len(q), 3)), np.zeros((len(q), 3)), np.tile(-self.gravity, (len(q), 1))
        out = []
        for i, (kind, _, _, axis, _) in enumerate(self.bodies):
            R, p = Rs[:, i], ps[:, i]
            a = a + _cross(wd, p) + _cross(w, _cross(w, p))
            w, wd, a = (np.einsum("nji,nj->ni", R, v) for v in (w, wd, a))  # R^T v
            if kind == "revolute":
                wd = wd + qdd[:, i, None] * axis + _cross(w, qd[:, i, None] * axis)
                w = w + qd[:, i, None] * axis
            else:
                a = a + qdd[:, i, None] * axis + 2 * _cross(w, qd[:, i, None] * axis)
            out.append((R, p, w, wd, a))
        return out

    def inverse_dynamics(self, q, qd, qdd):
        """Joint torques (forces for prismatic joints) for q, qd, qdd, with gravity and the
        payload (recursive Newton-Euler)."""
        one = np.ndim(q) == 1
        q, qd, qdd = (np.atleast_2d(np.asarray(x, dtype=float)) for x in (q, qd, qdd))
        motions = self._motions(q, qd, qdd)
        mass, H, Io = self.inertias()
        # The force and moment on each body for its own motion.
        f, m = [], []
        for i, (_, _, w, wd, a) in enumerate(motions):
            f.append(mass[i] * a + _cross(wd, H[i]) + _cross(w, _cross(w, H[i])))
            m.append(wd @ Io[i].T + _cross(w, w @ Io[i].T) + _cross(H[i], a))
        # Add up from the tool to the base: each body also carries the bodies after it.
        tau = np.zeros_like(q)
        for i in reversed(range(self.dof)):
            if i + 1 < self.dof:
                R, p = motions[i + 1][:2]
                fc = np.einsum("nij,nj->ni", R, f[i + 1])
                f[i] = f[i] + fc
                m[i] = m[i] + np.einsum("nij,nj->ni", R, m[i + 1]) + _cross(p, fc)
            kind, axis = self.bodies[i][0], self.bodies[i][3]
            tau[:, i] = (m[i] if kind == "revolute" else f[i]) @ axis
        return tau[0] if one else tau

    def tool_motion(self, q, qd, qdd):
        """Angular velocity, angular acceleration and the acceleration of the tool point
        minus gravity, in tool frame axes (the specific force a carried object needs)."""
        one = np.ndim(q) == 1
        q, qd, qdd = (np.atleast_2d(np.asarray(x, dtype=float)) for x in (q, qd, qdd))
        _, _, w, wd, a = self._motions(q, qd, qdd)[-1]
        R, p = self.tool
        a = a + _cross(wd, p) + _cross(w, _cross(w, p))
        out = (w @ R, wd @ R, a @ R)  # R^T v for each sample
        return tuple(x[0] for x in out) if one else out


class JointTorque(constraint.LinearConstraint):
    """|tau| <= limit for the joint torques of a RobotModel (with its payload).

    The same limit as vegam's ``constraint.JointTorque(model.inverse_dynamics, limit)``,
    which calls the dynamics once per point. This one runs them on all the
    gridpoints, or all the samples vegam checks, in one call: with the numpy
    model above that is about 50 times faster. With a compiled dynamics library
    (Pinocchio, ...), use ``constraint.JointTorque`` directly.

    Along the path, tau = M(q) qdd + C(q, qd) + g(q) with qd = q' s' and
    qdd = q' s'' + q'' s'^2, so tau = a u + b x + c in u = s'' and x = s'^2: rows
    F (a u + b x + c) <= g with F = [I; -I].
    """

    def __init__(self, model, limit):
        super().__init__()
        self.model, self.limit = model, np.asarray(limit, dtype=float)
        n = len(self.limit)
        self.F, self.g = np.vstack([np.eye(n), -np.eye(n)]), np.concatenate([self.limit, self.limit])

    @property
    def is_position_dependent(self):
        return False

    @property
    def has_static_part(self):
        return True  # gravity

    def compute_inequalities(self, path, gridpoints):
        q, qs, qss = path(gridpoints), path(gridpoints, 1), path(gridpoints, 2)
        zero = np.zeros_like(q)
        c = self.model.inverse_dynamics(q, zero, zero)
        a = self.model.inverse_dynamics(q, zero, qs) - c
        b = self.model.inverse_dynamics(q, qs, qss) - c
        return a, b, c, self.F, self.g

    def compute_limit_ratios(self, s, q, qd, qdd, qddd):
        return np.abs(self.model.inverse_dynamics(q, qd, qdd)) / self.limit


# ---------------------------------------------------------------------------
# A camera on the robot, and a limit on how fast points move across its image
# (motion blur), as in ../../ext/image_velocity.hpp.


class PinholeCamera:
    """A camera on the robot model's tool frame: z along the optical axis, x to
    the right of the image (u) and y down (v)."""

    def __init__(self, model, fx, fy, cx, cy):
        self.model, self.fx, self.fy, self.cx, self.cy = model, fx, fy, cx, cy

    def pixel_speed(self, q, qd, points):
        """Largest image speed [px/s] of the world points in front of the camera
        at each of the joint positions q (n, dof) and velocities qd (n, dof).

        A world point P is at p_c = R^T (P - o) in the camera frame and at
        u = fx X / Z + cx, v = fy Y / Z + cy in the image. With the camera's
        angular velocity w and origin velocity o' (world axes),
        d/dt p_c = R^T ((P - o) x w - o').
        """
        frames = [self.model.frames(qi) for qi in np.atleast_2d(q)]
        Z, U, R, o = (np.array(x) for x in zip(*frames))
        qd = np.atleast_2d(qd)
        w, od = np.einsum("nk,nki->ni", qd, Z), np.einsum("nk,nki->ni", qd, U)
        d = points[None, :, :] - o[:, None, :]  # (n, points, 3)
        pc = np.einsum("npi,nij->npj", d, R)  # R^T d
        vc = np.einsum("npi,nij->npj", np.cross(d, w[:, None, :]) - od[:, None, :], R)
        X, Y, depth = pc[..., 0], pc[..., 1], pc[..., 2]
        front = depth > 1e-3
        depth = np.where(front, depth, 1.0)
        du = self.fx * (vc[..., 0] * depth - X * vc[..., 2]) / depth**2
        dv = self.fy * (vc[..., 1] * depth - Y * vc[..., 2]) / depth**2
        return np.max(np.where(front, np.hypot(du, dv), 0.0), axis=1)


class ImageVelocity(constraint.LinearConstraint):
    """Pixel speed of ``points`` across the image at most ``limit`` px/s (times scale(s)).

    The pixel velocity is linear in the joint velocity, so along the path it is
    w(s) s' with w the pixel speed at q'(s): an upper bound s' <= limit / w on
    the path speed at each gridpoint (an xbound on x = s'^2), as for vegam's
    ToolVelocityNorm.
    """

    def __init__(self, camera, points, limit, scale=None):
        super().__init__()
        self.camera, self.points, self.limit, self.scale = camera, np.asarray(points, float), limit, scale

    @property
    def is_position_dependent(self):
        return self.scale is not None

    def limit_at(self, s):
        return self.limit * (self.scale(s) if self.scale else 1.0)

    def compute_xbound(self, path, gridpoints):
        w = self.camera.pixel_speed(path(gridpoints), path(gridpoints, 1), self.points)  # px per unit of s'
        limit = np.array([self.limit_at(s) for s in gridpoints])
        with np.errstate(divide="ignore"):
            return np.column_stack([np.zeros(len(gridpoints)), (limit / w) ** 2])

    def compute_limit_ratios(self, s, q, qd, qdd, qddd):
        limit = np.array([self.limit_at(si) for si in np.atleast_1d(s)])
        return (self.camera.pixel_speed(q, qd, self.points) / limit)[:, None]


# ---------------------------------------------------------------------------
# Limits that change along the path. vegam's constraints take ``scale(s)``,
# a factor on the limit at path position s.


def piecewise_linear(s, v):
    """Linear between the knots (s[i], v[i]), constant outside. A repeated knot
    position makes a step, as ``scale = { s, v }`` in the browser demos."""
    s, v = [float(x) for x in s], [float(x) for x in v]

    def scale(x):
        if x <= s[0]:
            return v[0]
        if x >= s[-1]:
            return v[-1]
        i = bisect.bisect_right(s, x)
        if s[i] <= s[i - 1]:
            return v[i]
        w = (x - s[i - 1]) / (s[i] - s[i - 1])
        return (1 - w) * v[i - 1] + w * v[i]

    return scale


def zone_scale(zones, start, end, off):
    """A factor of ``value`` in each zone ``(s0, s1, value)`` (the lowest where zones
    overlap) and ``off`` everywhere else. A large ``off`` switches a limit off
    outside its zones."""
    cuts = sorted({start, end, *(c for z in zones for c in z[:2] if start <= c <= end)})
    s, v = [], []
    for a, b in zip(cuts, cuts[1:]):
        mid = (a + b) / 2
        value = min([z[2] for z in zones if z[0] <= mid <= z[1]], default=off)
        if v and v[-1] == value:
            s[-1] = b
            continue
        s += [a, b]
        v += [value, value]
    return piecewise_linear(s, v)


# ---------------------------------------------------------------------------
# Sampling.


class Samples:
    """A trajectory every ``dt`` seconds (and at its end): t, s, q, qd, qdd, qddd."""

    def __init__(self, trajectory, dt):
        self.t, self.q, self.qd, self.qdd, self.qddd = trajectory.sample_at_cycle(dt)
        self.s = trajectory.eval_path_position(self.t)[0]

    def __len__(self):
        return len(self.t)


def sample(trajectory, dt):
    return Samples(trajectory, dt)
