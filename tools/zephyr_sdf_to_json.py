"""
Generate the headless Zephyr physics model from the Gazebo Zephyr SDF.

Reads:
    ardupilot_gazebo/models/gazebo-zephyr/physics/model.sdf   (links, joints)
    ardupilot_gazebo/models/gazebo-zephyr/ardupilot/model.sdf (LiftDrag plugins,
                                                               ArduPilotPlugin controls,
                                                               skid pad)

Writes:
    ardupilot/Tools/autotest/models/zephyr.json

The JSON is read by ArduPilot's `SIM_LiftDragPlane` (`liftdrag:` SITL model),
which redoes what Gazebo computes for this model: the LiftDrag surfaces, the
plugin's joint control loops, the composite rigid body and the skid pad. Every
vector is given in ArduPilot's body frame (x forward, y right, z down) with the
origin at the composite centre of gravity.

Re-run after any change to the Zephyr SDF:

    python tools/zephyr_sdf_to_json.py
"""

from __future__ import annotations

import json
import math
import os
import xml.etree.ElementTree as ET
from dataclasses import dataclass

import numpy as np
import numpy.typing as npt

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
MODEL_DIR = os.path.join(REPO_ROOT, "ardupilot_gazebo", "models", "gazebo-zephyr")
PHYSICS_SDF = os.path.join(MODEL_DIR, "physics", "model.sdf")
ARDUPILOT_SDF = os.path.join(MODEL_DIR, "ardupilot", "model.sdf")
OUT_JSON = os.path.join(
    REPO_ROOT, "ardupilot", "Tools", "autotest", "models", "zephyr.json"
)

Vec = npt.NDArray[np.float64]
Mat = npt.NDArray[np.float64]

# Model frame -> ArduPilot body FRD.
# The Zephyr flies along model -y with model +z up (LiftDrag <forward>0 -1 0>,
# <upward>0 0 1>), and its IMU sensor pose (roll pi, yaw -pi/2) gives the same
# axes: body x = -model y, body y = -model x, body z = -model z.
R_BODY_FROM_MODEL: Mat = np.array(
    [[0.0, -1.0, 0.0], [-1.0, 0.0, 0.0], [0.0, 0.0, -1.0]]
)

SDF_DEFAULT_MU = 1.0  # SDF 1.6 / ODE default friction coefficient


@dataclass
class Pose:
    """A rigid transform: position and rotation of a child frame in its parent."""

    pos: Vec
    rot: Mat

    def compose(self, child: Pose) -> Pose:
        """Return `child` (given in this frame) expressed in this frame's parent."""
        return Pose(self.pos + self.rot @ child.pos, self.rot @ child.rot)

    def apply(self, p: Vec) -> Vec:
        """Transform a point from this frame to its parent."""
        return self.pos + self.rot @ p


@dataclass
class Body:
    """Mass properties of one link, in the model frame."""

    mass: float
    cog: Vec
    inertia: Mat  # about the link's own CoG, model axes


def rpy_to_mat(roll: float, pitch: float, yaw: float) -> Mat:
    """SDF/ignition Euler angles: R = Rz(yaw) Ry(pitch) Rx(roll)."""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]], dtype=np.float64)
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]], dtype=np.float64)
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]], dtype=np.float64)
    return rz @ ry @ rx


def floats(text: str | None) -> list[float]:
    """Parse a whitespace-separated list of floats."""
    if text is None:
        raise ValueError("missing SDF value")
    return [float(v) for v in text.split()]


def vec(text: str | None) -> Vec:
    """Parse a 3-vector."""
    values = floats(text)
    if len(values) != 3:
        raise ValueError(f"expected 3 values, got {text!r}")
    return np.array(values, dtype=np.float64)


def scalar(elem: ET.Element, tag: str, default: float | None = None) -> float:
    """Read a float child element, with an optional default."""
    text = elem.findtext(tag)
    if text is None:
        if default is None:
            raise ValueError(f"<{elem.tag} {elem.get('name')}> has no <{tag}>")
        return default
    return float(text)


def pose_of(elem: ET.Element | None) -> Pose:
    """Parse an element's <pose> (identity if absent)."""
    text = None if elem is None else elem.findtext("pose")
    if text is None:
        return Pose(np.zeros(3), np.eye(3))
    v = floats(text)
    return Pose(np.array(v[:3], dtype=np.float64), rpy_to_mat(v[3], v[4], v[5]))


def link_body(link: ET.Element, link_pose: Pose) -> Body:
    """Mass properties of a link, in the frame `link_pose` is given in."""
    inertial = link.find("inertial")
    if inertial is None:
        raise ValueError(f"link {link.get('name')} has no <inertial>")
    in_pose = link_pose.compose(pose_of(inertial))
    inertia_elem = inertial.find("inertia")
    if inertia_elem is None:
        raise ValueError(f"link {link.get('name')} has no <inertia>")
    ixx, iyy, izz = (scalar(inertia_elem, t) for t in ("ixx", "iyy", "izz"))
    ixy, ixz, iyz = (scalar(inertia_elem, t, 0.0) for t in ("ixy", "ixz", "iyz"))
    local = np.array(
        [[ixx, ixy, ixz], [ixy, iyy, iyz], [ixz, iyz, izz]], dtype=np.float64
    )
    return Body(
        mass=scalar(inertial, "mass"),
        cog=in_pose.pos,
        inertia=in_pose.rot @ local @ in_pose.rot.T,
    )


def shifted_inertia(body: Body, point: Vec) -> Mat:
    """Inertia tensor of `body` about `point` (parallel-axis theorem)."""
    d = body.cog - point
    return body.inertia + body.mass * (float(d @ d) * np.eye(3) - np.outer(d, d))


def axis_inertia(body: Body, point: Vec, axis: Vec) -> float:
    """Moment of inertia of `body` about the line through `point` along `axis`."""
    u = axis / np.linalg.norm(axis)
    return float(u @ shifted_inertia(body, point) @ u)


def find_named(root: ET.Element, tag: str, name: str) -> ET.Element:
    """Find the unique `<tag name=...>` element."""
    for elem in root.iter(tag):
        if elem.get("name") == name:
            return elem
    raise ValueError(f"<{tag} name={name!r}> not found")


def short(scoped: str) -> str:
    """Strip the model scope from a Gazebo name (`zephyr::wing` -> `wing`)."""
    return scoped.split("::")[-1]


def to_body(v: Vec) -> list[float]:
    """Rotate a model-frame vector into body axes, as a JSON list."""
    return [round(float(x), 9) for x in R_BODY_FROM_MODEL @ v]


def main() -> None:  # noqa: PLR0915  (one linear pass over the SDF)
    """Build zephyr.json from the two Zephyr SDF files."""
    phys = ET.parse(PHYSICS_SDF).getroot().find("model")
    ardu = ET.parse(ARDUPILOT_SDF).getroot().find("model")
    if phys is None or ardu is None:
        raise ValueError("no <model> in the Zephyr SDF")

    # Frames. "Model frame" below = the physics model's frame (= wing link, which
    # has no pose). The ardupilot model includes it at <include><pose>, so its
    # own elements (skid pad) are shifted back by that pose.
    include = ardu.find("include")
    outer_from_phys = pose_of(include)
    phys_from_outer = Pose(
        -outer_from_phys.rot.T @ outer_from_phys.pos, outer_from_phys.rot.T
    )

    link_poses: dict[str, Pose] = {}
    bodies: dict[str, Body] = {}
    for link_elem in phys.findall("link"):
        name = link_elem.get("name", "")
        link_poses[name] = pose_of(link_elem)
        bodies[name] = link_body(link_elem, link_poses[name])
    skid = find_named(ardu, "link", "skid_pad")
    link_poses["skid_pad"] = phys_from_outer.compose(pose_of(skid))
    bodies["skid_pad"] = link_body(skid, link_poses["skid_pad"])

    # Composite rigid body (flaps and propeller included at rest).
    mass = sum(b.mass for b in bodies.values())
    cog = sum((b.mass * b.cog for b in bodies.values()), np.zeros(3)) / mass
    inertia_model = sum(
        (shifted_inertia(b, cog) for b in bodies.values()), np.zeros((3, 3))
    )
    inertia_body = R_BODY_FROM_MODEL @ inertia_model @ R_BODY_FROM_MODEL.T

    def body_point(p_model: Vec) -> list[float]:
        return to_body(p_model - cog)

    # Joints driven by the ArduPilot plugin.
    plugin = find_named(ardu, "plugin", "arduplane_plugin")
    joints: list[dict[str, object]] = []
    joint_index: dict[str, int] = {}
    rotor: dict[str, object] | None = None
    rotor_link = ""
    for control in plugin.findall("control"):
        jname = short(control.findtext("jointName", ""))
        joint = find_named(phys, "joint", jname)
        child = joint.findtext("child", "")
        axis_elem = joint.find("axis")
        if axis_elem is None:
            raise ValueError(f"joint {jname} has no <axis>")
        child_pose = link_poses[child]
        joint_pose = child_pose.compose(pose_of(joint))
        axis_local = vec(axis_elem.findtext("xyz"))
        use_parent = axis_elem.findtext("use_parent_model_frame", "0").strip()
        axis_model = (
            axis_local if use_parent in ("1", "true") else joint_pose.rot @ axis_local
        )
        axis_model = axis_model / np.linalg.norm(axis_model)
        dyn = axis_elem.find("dynamics")
        limit = axis_elem.find("limit")
        jtype = control.findtext("type", "").strip().lower()
        entry: dict[str, object] = {
            "name": jname,
            "type": jtype,
            "channel": int(control.get("channel", "-1")),
            "multiplier": scalar(control, "multiplier", 1.0),
            "offset": scalar(control, "offset", 0.0),
            "p_gain": scalar(control, "p_gain", 0.0),
            "i_gain": scalar(control, "i_gain", 0.0),
            "d_gain": scalar(control, "d_gain", 0.0),
            "i_max": scalar(control, "i_max", 0.0),
            "i_min": scalar(control, "i_min", 0.0),
            "cmd_max": scalar(control, "cmd_max", 0.0),
            "cmd_min": scalar(control, "cmd_min", 0.0),
            "inertia": round(
                axis_inertia(bodies[child], joint_pose.pos, axis_model), 12
            ),
            "damping": 0.0 if dyn is None else scalar(dyn, "damping", 0.0),
            "lower": -1e16 if limit is None else scalar(limit, "lower", -1e16),
            "upper": 1e16 if limit is None else scalar(limit, "upper", 1e16),
            "axis": to_body(axis_model),
        }
        if jtype == "velocity":
            if rotor is not None:
                raise ValueError("more than one VELOCITY (rotor) joint")
            rotor = {"joint": len(joints), "hub": body_point(joint_pose.pos)}
            rotor_link = child
        joint_index[jname] = len(joints)
        joints.append(entry)
    if rotor is None:
        raise ValueError("no VELOCITY (rotor) joint")

    # LiftDrag surfaces.
    surfaces: list[dict[str, object]] = []
    air_density: float | None = None
    for ld in ardu.findall("plugin"):
        if ld.get("filename") != "libLiftDragPlugin.so":
            continue
        link = short(ld.findtext("link_name", ""))
        lp = link_poses[link]
        cp_model = lp.apply(vec(ld.findtext("cp")))
        forward = lp.rot @ vec(ld.findtext("forward"))
        upward = lp.rot @ vec(ld.findtext("upward"))
        rho = scalar(ld, "air_density", 1.2041)
        if air_density is not None and rho != air_density:
            raise ValueError("LiftDrag surfaces disagree on air_density")
        air_density = rho
        ctrl = ld.findtext("control_joint_name")
        on_rotor = link == rotor_link
        surface: dict[str, object] = {
            "name": ld.get("name", ""),
            "a0": scalar(ld, "a0", 0.0),
            "cla": scalar(ld, "cla", 1.0),
            "cda": scalar(ld, "cda", 0.01),
            "cma": scalar(ld, "cma", 0.0),
            "alpha_stall": scalar(ld, "alpha_stall", 0.5 * math.pi),
            "cla_stall": scalar(ld, "cla_stall", 0.0),
            "cda_stall": scalar(ld, "cda_stall", 1.0),
            "cma_stall": scalar(ld, "cma_stall", 0.0),
            "area": scalar(ld, "area", 1.0),
            "radial_symmetry": ld.findtext("radial_symmetry", "0").strip()
            in ("1", "true"),
            "forward": to_body(forward),
            "upward": to_body(upward),
            "on_rotor": on_rotor,
            "control_joint": -1 if ctrl is None else joint_index[short(ctrl)],
            "control_joint_rad_to_cl": scalar(ld, "control_joint_rad_to_cl", 4.0),
        }
        if on_rotor:
            hub = link_poses[link].pos
            # cp relative to the hub at rotor angle 0
            surface["cp"] = to_body(cp_model - hub)
        else:
            surface["cp"] = body_point(cp_model)
        # Gazebo (ODE) reads the velocity at cp from the link origin, but applies
        # the force at cp from the link's CoG (AddForceAtRelativePosition hands
        # cp to ODE, whose body frame is centred on the CoG): the force acts at
        # cp + this offset. For the wing, 0.12 m forward of cp.
        surface["force_offset"] = to_body(bodies[link].cog - lp.pos)
        surfaces.append(surface)

    # Ground contact: the skid pad's bottom face carries the model on the
    # ground. Its four bottom corners are the contact points; Gazebo (ODE)
    # takes the smaller friction of the two surfaces, and the worlds' ground
    # uses the SDF default (1), so the pad's own values apply.
    collision = skid.find("collision")
    if collision is None:
        raise ValueError("skid pad has no collision")
    size = vec(collision.findtext("geometry/box/size"))
    col_pose = link_poses["skid_pad"].compose(pose_of(collision))
    corners = [
        body_point(col_pose.apply(np.array([sx * size[0], sy * size[1], -size[2]]) / 2))
        for sx in (-1, 1)
        for sy in (-1, 1)
    ]
    bottom_model = col_pose.apply(np.array([0.0, 0.0, -size[2] / 2]))
    frame_height = float((R_BODY_FROM_MODEL @ (bottom_model - cog))[2])
    friction = collision.find("surface/friction/ode")
    contact_elem = collision.find("surface/contact/ode")
    fdir1 = (
        col_pose.rot @ vec(friction.findtext("fdir1"))
        if friction is not None and friction.findtext("fdir1") is not None
        else col_pose.rot @ np.array([1.0, 0.0, 0.0])
    )
    contact: dict[str, object] = {
        "points": corners,
        "kp": 1e5 if contact_elem is None else scalar(contact_elem, "kp", 1e5),
        "mu": SDF_DEFAULT_MU
        if friction is None
        else min(scalar(friction, "mu", SDF_DEFAULT_MU), SDF_DEFAULT_MU),
        "mu2": SDF_DEFAULT_MU
        if friction is None
        else min(scalar(friction, "mu2", SDF_DEFAULT_MU), SDF_DEFAULT_MU),
        "fdir1": to_body(fdir1),
    }

    out: dict[str, object] = {
        "_comment": "Generated by tools/zephyr_sdf_to_json.py from the Gazebo "
        "Zephyr SDF; do not edit by hand. Body axes FRD, origin at the CoG.",
        "mass": round(mass, 9),
        "inertia": [[round(float(x), 9) for x in row] for row in inertia_body],
        "air_density": air_density,
        "frame_height": round(frame_height, 9),
        "contact": contact,
        "rotor": rotor,
        "joints": joints,
        "surfaces": surfaces,
    }
    with open(OUT_JSON, "w") as f:
        json.dump(out, f, indent=2)
        f.write("\n")
    print(f"✅ Zephyr model written to {OUT_JSON}")
    print(f"   mass {mass:.3f} kg, CoG (model frame) {np.round(cog, 4).tolist()}")
    print(f"   inertia (body) diag {np.round(np.diag(inertia_body), 5).tolist()}")


if __name__ == "__main__":
    main()
