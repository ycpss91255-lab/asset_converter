"""Numeric checks shared by the IR and model conversion."""

from __future__ import annotations

import math
import xml.etree.ElementTree as ET
from functools import cache
from pathlib import Path
from typing import TYPE_CHECKING, Mapping

from asset_converter.errors import ConvertError
from asset_converter.ir.errors import IRError
from asset_converter.mesh_extents import mesh_extents

if TYPE_CHECKING:
    from asset_converter.ir.model import Drive


MIN_MESH_EXTENT_M = 0.001
MAX_MESH_EXTENT_M = 50
MAX_LINK_MASS_KG = 10_000
MAX_COLLISION_DENSITY_KG_M3 = 1_000_000


def _collision_box_volume(collision, mesh_volumes):
    """Conservative volume estimate for one collision, in cubic metres."""
    shape = collision.find("geometry/*")
    if shape is None:
        return None
    if shape.tag == "mesh":
        return mesh_volumes.get(shape)
    try:
        if shape.tag == "box":
            x, y, z = map(float, shape.attrib["size"].split())
        elif shape.tag in ("cylinder", "sphere"):
            x = y = 2 * float(shape.attrib["radius"])
            z = x if shape.tag == "sphere" else float(shape.attrib["length"])
        else:
            return None
    except (KeyError, ValueError):
        return None
    return x * y * z if min(x, y, z) > 0 else None


def unit_problems(robot: ET.Element, mesh_paths: Mapping[ET.Element, Path]) -> list[str]:
    """Check mesh dimensions per use and mass per link, collecting all findings."""
    problems = []
    mesh_volumes = {}
    raw_extents = cache(mesh_extents)  # Reuse geometry only within this URDF.
    for mesh, path in mesh_paths.items():
        uri = mesh.attrib["filename"]
        try:
            scale = tuple(map(float, mesh.get("scale", "1 1 1").split()))
        except ValueError:
            scale = ()
        if len(scale) != 3 or not all(map(math.isfinite, scale)):
            problems.append(f"mesh {uri!r} scale must have three finite components")
            continue
        extents = raw_extents(path)
        if extents is None:
            continue
        size = tuple(d * abs(s) for d, s in zip(extents, scale, strict=True))
        longest = max(size)
        if longest > MAX_MESH_EXTENT_M:
            problems.append(f"mesh {uri!r}: scaled extent {longest:g} m exceeds "
                            f'{MAX_MESH_EXTENT_M} m; for mm use scale="0.001 0.001 0.001"')
        elif longest < MIN_MESH_EXTENT_M:
            problems.append(f"mesh {uri!r}: all scaled extents are below {MIN_MESH_EXTENT_M:g} m "
                            "(check mesh units and scale)")
        mesh_volumes[mesh] = math.prod(size)

    for link in robot.findall("link"):
        mass = link.find("inertial/mass")
        if mass is None:
            continue
        try:
            kg = float(mass.get("value", ""))
        except ValueError:
            continue
        name = link.get("name")
        if kg > MAX_LINK_MASS_KG:
            problems.append(f"link {name!r}: mass {kg:g} kg exceeds {MAX_LINK_MASS_KG} kg "
                            "(check mass units)")
        volumes = [_collision_box_volume(c, mesh_volumes) for c in link.findall("collision")]
        if volumes and all(v is not None and v > 0 for v in volumes):
            volume = sum(volumes)
            if kg > MAX_COLLISION_DENSITY_KG_M3 * volume:
                problems.append(f"link {name!r}: mass {kg:g} kg for collision bounding boxes "
                                f"of {volume:g} m³ exceeds {MAX_COLLISION_DENSITY_KG_M3} kg/m³ "
                                "(check mass units and collision scale)")
    return problems


def check_number(value, field="value"):
    """Return ``value`` as float; reject bool, non-numbers, nan and inf."""
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise IRError(field, f"must be a number, got {value!r}")
    value = float(value)
    if not math.isfinite(value):
        raise IRError(field, f"must be finite, got {value!r}")
    return value


def _reject_infinite_joint_value(name: str, field: str, raw: object) -> None:
    value = raw
    if isinstance(raw, str):
        try:
            value = float(raw)
        except ValueError:
            return  # The field's parser handles malformed input.
    if isinstance(value, float) and math.isinf(value):
        raise ConvertError(f"joint {name!r} {field} must be finite, got {raw!r}")


def check_joint_values(robot: ET.Element, drives: Mapping[str, Drive] | None) -> None:
    """Reject infinite joint limits, dynamics and armature before backend import."""
    fields = {"limit": ("effort", "velocity"), "dynamics": ("damping", "friction")}
    for joint in robot.findall("joint"):
        name = joint.get("name", "")
        for child in joint:
            for field in fields.get(child.tag, ()):
                if field in child.attrib:
                    _reject_infinite_joint_value(name, field, child.attrib[field])
    for name, drive in (drives or {}).items():
        if "armature_kgm2" in drive.extras:
            _reject_infinite_joint_value(
                name, "extras.armature_kgm2", drive.extras["armature_kgm2"]
            )
