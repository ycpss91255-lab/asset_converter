"""Expand URDF/xacro sources and read their simulator-neutral robot model."""

from __future__ import annotations

import json
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET
from contextlib import contextmanager
from pathlib import Path
from typing import Iterator, Mapping

from asset_converter.errors import ConvertError
from asset_converter.ir.model import (
    Geometry, Inertial, Joint, JointDynamics, JointLimit, Link, Material, Mimic, Pose, Robot, Shape,
)
from asset_converter.preflight import PreflightError


@contextmanager
def model_input(
    source: Path, packages: Mapping[str, str | Path] | None, args: Mapping[str, str] | None,
) -> Iterator[tuple[Path, Mapping[str, str | Path] | None]]:
    if source.suffix.lower() != ".xacro":
        yield source.resolve(), packages
        return

    stem = source.stem.removesuffix(".urdf")
    source = source.resolve()
    roots = {name: str((source.parent / path).resolve()) for name, path in (packages or {}).items()}
    with tempfile.TemporaryDirectory(prefix="asset_converter_xacro_") as tmp:
        urdf = Path(tmp) / (stem + ".urdf")
        # xacro's include stack, argument context and path resolver are process globals.
        try:
            result = subprocess.run(
                [sys.executable, "-m", "asset_converter.frontends.xacro", str(source), str(urdf)],
                input=json.dumps([roots, dict(args or {})]), text=True, stderr=subprocess.PIPE,
            )
        except OSError as exc:
            raise ConvertError(f"cannot expand {source}: {exc}") from exc
        if result.returncode:
            reason = result.stderr.strip() or f"xacro worker exited {result.returncode}"
            raise ConvertError(f"cannot expand {source}: {reason}")
        if result.stderr:
            sys.stderr.write(result.stderr)
        try:
            yield urdf, roots
        except PreflightError as exc:
            raise ConvertError(f"{source}: {exc}") from exc


def _vector(element, key, default):
    if element is None or key not in element.attrib:
        return default
    return tuple(map(float, element.attrib[key].split()))


def _pose(element):
    origin = element.find("origin")
    return Pose(_vector(origin, "xyz", (0, 0, 0)), _vector(origin, "rpy", (0, 0, 0)))


def _numbers(element, keys):
    return {key: float(element.attrib[key]) for key in keys if key in element.attrib}


def _material(element):
    texture = element.find("texture")
    return Material(element.get("name"), _vector(element.find("color"), "rgba", None),
                    texture.get("filename") if texture is not None else None)


def _shape(element, materials):
    geometry = None
    shape = element.find("geometry/*")
    if shape is not None:
        geometry = Geometry(shape.tag, filename=shape.get("filename"),
                            scale=_vector(shape, "scale", (1, 1, 1)),
                            size=_vector(shape, "size", None),
                            **_numbers(shape, ("radius", "length")))
    material = None
    reference = element.find("material")
    if reference is not None:
        material = _material(reference)
        if material.rgba is None and material.texture is None:
            material = materials.get(material.name, material)
    return Shape(element.get("name"), _pose(element), geometry, material)


def _inertial(element):
    block = element.find("inertial")
    if block is None:
        return None
    mass = block.find("mass")
    tensor = block.find("inertia")
    if mass is None or tensor is None:
        raise ValueError(f"link {element.get('name')!r}: <inertial> requires mass and inertia")
    keys = ("ixx", "ixy", "ixz", "iyy", "iyz", "izz")
    components = tuple(float(tensor.attrib[key]) for key in keys)
    pose = _pose(block)
    return Inertial(float(mass.attrib["value"]), components, pose.xyz, pose.rpy)


def _link(element, materials):
    return Link(element.attrib["name"], _inertial(element),
                tuple(_shape(v, materials) for v in element.findall("visual")),
                tuple(_shape(c, materials) for c in element.findall("collision")))


def _limit(element):
    if element is None:
        return None
    values = _numbers(element, ("lower", "upper", "effort", "velocity"))
    if "lower" in values and "upper" in values and values["lower"] > values["upper"]:
        raise ValueError(f"needs lower < upper, got [{element.attrib['lower']}, {element.attrib['upper']}]")
    return JointLimit(**values)


def _joint(element):
    name = element.attrib["name"]
    parent, child = element.find("parent"), element.find("child")
    if parent is None or child is None:
        raise ValueError(f"joint {name!r} requires a parent and child")
    try:
        dynamics = element.find("dynamics")
        if dynamics is not None:
            dynamics = JointDynamics(**_numbers(dynamics, ("damping", "friction")))
        mimic = element.find("mimic")
        if mimic is not None:
            mimic = Mimic(mimic.attrib["joint"], **_numbers(mimic, ("multiplier", "offset")))
        return Joint(
            name, element.attrib["type"], parent.attrib["link"], child.attrib["link"],
            origin=_pose(element), axis=_vector(element.find("axis"), "xyz", (1, 0, 0)),
            limit=_limit(element.find("limit")), dynamics=dynamics, mimic=mimic,
        )
    except (KeyError, ValueError) as exc:
        raise ValueError(f"joint {name!r} {exc}") from exc


def parse_robot(root: ET.Element, source: Path, *, drives=None, sensors=None) -> Robot:
    """Build the IR from the same expanded XML tree used by preflight."""
    if root.tag != "robot":
        raise ConvertError(f"{source}: expected a URDF <robot> root")
    try:
        materials = {m.get("name"): _material(m) for m in root.findall("material")}
        for m in root.findall("link/visual/material"):
            if m.get("name") and len(m):
                materials.setdefault(m.attrib["name"], _material(m))
        links = tuple(_link(link, materials) for link in root.findall("link"))
        joints = tuple(_joint(joint) for joint in root.findall("joint"))
        return Robot(root.attrib["name"], links, joints, sensors=sensors or (), drives=drives or {})
    except (KeyError, ValueError) as exc:
        raise ConvertError(f"{source}: {exc}") from exc


def load_model(source: str | Path, *, packages=None, xacro_args=None) -> Robot:
    """Read a URDF or expand a xacro with the supplied package map and arguments."""
    with model_input(Path(source), packages, xacro_args) as (urdf, _):
        try:
            root = ET.parse(urdf).getroot()
        except (ET.ParseError, OSError) as exc:
            raise ConvertError(f"cannot parse URDF {source}: {exc}") from exc
        return parse_robot(root, Path(source))
