"""Reference inverse dynamics for tests/dynamics.mjs, computed with Pinocchio.

    python tests/fixtures/make_dynamics_fixtures.py [ur5e.urdf]

Reads the UR5e URDF of vegam's examples (examples/ur5e/ur5e.urdf at the
revision pinned in ext/CMakeLists.txt, downloaded from GitHub unless a local
copy is given), and writes tests/fixtures/ur5e_dynamics.json:

- `chain`: the serial chain from the root to tool0 in the format of
  vegam.RobotModel.fromChain (URDF joint origins and axes, child link
  inertials), as the extension would load it;
- `samples`: random (q, qd, qdd) with Pinocchio's RNEA torques, without and
  with a payload on tool0, and the mass matrix (CRBA).

Needs `pip install pin` (Pinocchio 3).
"""

import json
import re
import sys
import urllib.request
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import pinocchio as pin

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
TIP = "tool0"
SAMPLES = 40
PAYLOAD = {
    "mass": 3.5,
    "com": [0.012, -0.021, 0.085],
    # About the centre of mass, tool0 axes: ixx ixy ixz iyy iyz izz.
    "inertia": [0.021, 0.0012, -0.0008, 0.017, 0.0005, 0.011],
}


def floats(text, default):
    return [float(x) for x in text.split()] if text else default


def serial_chain(urdf, tip):
    """Joints from the root link to `tip`, each with the inertial of its child link."""
    root = ET.fromstring(urdf)
    links = {link.get("name"): link for link in root.findall("link")}
    parent_joint = {j.find("child").get("link"): j for j in root.findall("joint")}
    path = []
    link = tip
    while link in parent_joint:
        joint = parent_joint[link]
        path.append(joint)
        link = joint.find("parent").get("link")
    chain = []
    for joint in reversed(path):
        origin = joint.find("origin")
        entry = {
            "name": joint.get("name"),
            "type": {"continuous": "revolute"}.get(joint.get("type"), joint.get("type")),
            "xyz": floats(origin.get("xyz") if origin is not None else None, [0, 0, 0]),
            "rpy": floats(origin.get("rpy") if origin is not None else None, [0, 0, 0]),
        }
        if entry["type"] not in ("fixed", "revolute", "prismatic"):
            raise ValueError(f"unsupported joint type {joint.get('type')}")
        if entry["type"] != "fixed":
            axis = joint.find("axis")
            entry["axis"] = floats(axis.get("xyz") if axis is not None else None, [1, 0, 0])
        inertial = links[joint.find("child").get("link")].find("inertial")
        if inertial is not None:
            o, i = inertial.find("origin"), inertial.find("inertia")
            entry["inertial"] = {
                "mass": float(inertial.find("mass").get("value")),
                "xyz": floats(o.get("xyz") if o is not None else None, [0, 0, 0]),
                "rpy": floats(o.get("rpy") if o is not None else None, [0, 0, 0]),
                "inertia": [float(i.get(k)) for k in ("ixx", "ixy", "ixz", "iyy", "iyz", "izz")],
            }
        chain.append(entry)
    return chain


def main():
    revision = re.search(r"set\(VEGAM_REVISION (\w+)", (ROOT / "ext/CMakeLists.txt").read_text())[1]
    if len(sys.argv) > 1:
        urdf = Path(sys.argv[1]).read_text()
    else:
        url = f"https://raw.githubusercontent.com/hashb/vegam-topp3-dev/{revision}/examples/ur5e/ur5e.urdf"
        urdf = urllib.request.urlopen(url).read().decode()

    model = pin.buildModelFromXML(urdf)
    data = model.createData()
    tool = model.frames[model.getFrameId(TIP)]

    # The payload on tool0, as a body of the last joint.
    i = PAYLOAD["inertia"]
    inertia = np.array([[i[0], i[1], i[2]], [i[1], i[3], i[4]], [i[2], i[4], i[5]]])
    loaded = pin.Model(model)
    loaded.appendBodyToJoint(tool.parentJoint, pin.Inertia(PAYLOAD["mass"], np.array(PAYLOAD["com"]), inertia),
                             tool.placement)  # fmt: skip
    loaded_data = loaded.createData()

    rng = np.random.default_rng(20261213)
    samples = []
    for k in range(SAMPLES):
        q = rng.uniform(-np.pi, np.pi, model.nv)
        qd = rng.uniform(-3, 3, model.nv) if k else np.zeros(model.nv)
        qdd = rng.uniform(-10, 10, model.nv) if k else np.zeros(model.nv)
        M = pin.crba(model, data, q)
        M = np.triu(M) + np.triu(M, 1).T
        pin.framesForwardKinematics(model, data, q)
        pose = data.oMf[model.getFrameId(TIP)].homogeneous
        samples.append({
            "q": q.tolist(),
            "qd": qd.tolist(),
            "qdd": qdd.tolist(),
            "tau": pin.rnea(model, data, q, qd, qdd).tolist(),
            "tauPayload": pin.rnea(loaded, loaded_data, q, qd, qdd).tolist(),
            "massMatrix": M.reshape(-1).tolist(),
            "toolPose": pose.tolist(),
        })  # fmt: skip

    out = {
        "source": f"hashb/vegam-topp3-dev {revision} examples/ur5e/ur5e.urdf",
        "generator": f"tests/fixtures/make_dynamics_fixtures.py, Pinocchio {pin.__version__}",
        "tip": TIP,
        "gravity": model.gravity.linear.tolist(),
        "chain": serial_chain(urdf, TIP),
        "payload": PAYLOAD,
        "samples": samples,
    }
    path = HERE / "ur5e_dynamics.json"
    path.write_text(json.dumps(out, indent=1) + "\n")
    print(f"wrote {path.relative_to(ROOT)}")


if __name__ == "__main__":
    main()
