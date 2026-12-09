"""Compute the expected link inertias in SI units from the expanded URDF."""

from collections import defaultdict
from dataclasses import dataclass, field
from typing import TypeAlias

import numpy as np
from scipy.spatial.transform import Rotation

from asset_converter.backends.gazebo.sensors import preserve_sensor_mounts
from asset_converter.frontends.sensors import load_sensors
from asset_converter.world_link import WORLD_LINK_NAME


LinkPhysics: TypeAlias = tuple[float, list[float]]


@dataclass
class Physics:
    # Each link holds mass (kg) and the three principal moments (kg m²).
    links: dict[str, LinkPhysics] = field(default_factory=dict)
    joints: dict[str, str] = field(default_factory=dict)


def _pose(element):
    origin = element.find("origin")
    if origin is None:
        return np.eye(3), np.zeros(3)
    rpy = [float(v) for v in origin.get("rpy", "0 0 0").split()]
    xyz = [float(v) for v in origin.get("xyz", "0 0 0").split()]
    return Rotation.from_euler("xyz", rpy).as_matrix(), np.array(xyz)


def _inertial(link):
    inertial = link.find("inertial")
    if inertial is None:
        return 0., np.zeros(3), np.zeros((3, 3))
    mass = inertial.find("mass")
    inertia = inertial.find("inertia")
    if mass is None or inertia is None:
        raise ValueError(f"incomplete inertial for link {link.get('name')!r}")
    ixx, ixy, ixz, iyy, iyz, izz = (
        float(inertia.attrib[key]) for key in ("ixx", "ixy", "ixz", "iyy", "iyz", "izz")
    )
    tensor = np.array([[ixx, ixy, ixz], [ixy, iyy, iyz], [ixz, iyz, izz]])
    rotation, com = _pose(inertial)
    return float(mass.attrib["value"]), com, rotation @ tensor @ rotation.T


def _combined(parts):
    mass = sum(m for m, _, _ in parts)
    center = sum(m * p for m, p, _ in parts) / mass if mass else np.zeros(3)
    tensor = np.zeros((3, 3))
    for m, p, inertia in parts:
        d = p - center
        tensor += inertia + m * (d.dot(d) * np.eye(3) - np.outer(d, d))
    return mass, np.linalg.eigvalsh(tensor).tolist()


def urdf_physics(robot, target, sensors, *, sensor_root=None):
    links = {link.attrib["name"]: link for link in robot.findall("link")}
    joints = robot.findall("joint")
    children = {j.find("child").attrib["link"] for j in joints}
    root, = links.keys() - children
    anchored = root == WORLD_LINK_NAME
    if anchored:
        del links[root]

    if target == "gazebo" and sensors is not None:
        preserve_sensor_mounts(robot, load_sensors(sensors, sensor_root=sensor_root))
    hints = {(ext.get("reference"), hint.tag) for ext in robot.findall("gazebo")
             for hint in ext if (hint.text or "").strip().lower() in {"true", "1"}}

    result = Physics()
    merged = {}
    # MJCF represents fixed joints implicitly by the parent-child body edge.
    weld_names = {}
    for joint in joints:
        name, kind = joint.attrib["name"], joint.attrib["type"]
        parent = joint.find("parent").attrib["link"]
        child = joint.find("child").attrib["link"]
        if kind == "fixed":
            if target == "gazebo" and parent != WORLD_LINK_NAME:
                if (name, "preserveFixedJoint") not in hints:
                    if (name, "disableFixedJointLumping") in hints:
                        kind = "revolute"
                    else:
                        merged[child] = (parent, *_pose(joint))
                        continue
            if target == "mujoco":
                weld_names[parent, child] = name
        result.joints[name] = kind

    # An empty floating footprint is a coordinate frame in the USD output.
    if target == "isaac" and not anchored and len(links[root]) == 0:
        del links[root]
        for joint in joints:
            if joint.find("parent").get("link") == root and joint.get("type") == "fixed":
                del result.joints[joint.attrib["name"]]

    groups = defaultdict(list)
    for name, link in links.items():
        mass, com, tensor = _inertial(link)
        ancestors = set()
        while name in merged:
            if name in ancestors:
                raise ValueError(f"fixed joints form a cycle at {name!r}")
            ancestors.add(name)
            name, rotation, offset = merged[name]
            com = rotation @ com + offset
            tensor = rotation @ tensor @ rotation.T
        groups[name].append((mass, com, tensor))
    result.links = {name: _combined(parts) for name, parts in groups.items()}
    return result, weld_names, root
