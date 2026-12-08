"""URDF -> USD conversion wrapper.

Calls urdf-usd-converter with an explicit ``package://`` map, then applies the
world link rule, the URDF-derived drives, the contact friction and the sensors.

The converter only auto-resolves ``package://`` when the URDF sits inside the
package tree, and when a mesh cannot be resolved it logs a warning and emits an
empty Xform (silent degradation, which also drops collision). After shared
preflight validation, this backend compares URDF mesh references with Mesh
prims in the output and raises ConvertError when some are missing.
"""

from __future__ import annotations

import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Mapping

from pxr import Tf, Usd, UsdGeom
from urdf_usd_converter import Converter

from asset_converter.contact_usd import apply_contact
from asset_converter.convert import ConvertError
from asset_converter.drive import apply_drives
from asset_converter.sensors.apply import apply_sensors
from asset_converter.world_link import apply_world_link_rule


def _ros_packages(
    packages: Mapping[str, str | Path] | None, urdf_dir: Path
) -> list[dict[str, str]]:
    """Absolute package paths (relative ones are relative to the URDF dir)."""
    result = []
    for name, path in (packages or {}).items():
        p = Path(path)
        if not p.is_absolute():
            p = urdf_dir / p
        result.append({"name": name, "path": str(p.resolve())})
    return result


def _count_urdf_meshes(urdf_path: Path) -> dict[str, int]:
    try:
        root = ET.parse(str(urdf_path)).getroot()
    except ET.ParseError as e:
        raise ConvertError(f"cannot parse URDF {urdf_path}: {e}") from e
    counts = {"visual": 0, "collision": 0}
    for kind in counts:
        for elem in root.iter(kind):
            if elem.find("geometry/mesh") is not None:
                counts[kind] += 1
    return counts


def _check_meshes(urdf_path: Path, usd_path: Path) -> None:
    expected = _count_urdf_meshes(urdf_path)
    stage = Usd.Stage.Open(str(usd_path))
    found = {"visual": 0, "collision": 0}
    for prim in stage.Traverse():
        if prim.IsA(UsdGeom.Mesh):
            purpose = UsdGeom.Imageable(prim).GetPurposeAttr().Get()
            found["collision" if purpose == UsdGeom.Tokens.guide else "visual"] += 1
    missing = {k: expected[k] - found[k] for k in expected if found[k] < expected[k]}
    if missing:
        raise ConvertError(
            f"{urdf_path}: mesh(es) missing in converter output "
            f"({', '.join(f'{n} {k}' for k, n in missing.items())}); "
            "unresolved package:// or missing mesh file? pass `packages`"
        )


def convert_into(urdf, stage, packages, contact, drives, sensor_list) -> Path:
    """Convert and post-process inside ``stage``; returns the usda path
    relative to it."""
    converter = Converter(ros_packages=_ros_packages(packages, urdf.parent))
    try:
        asset = converter.convert(str(urdf), str(stage))
    except (ValueError, Tf.ErrorException) as e:
        raise ConvertError(f"cannot convert {urdf}: {e}") from e
    usd_path = Path(asset.path)
    if not usd_path.is_absolute():
        usd_path = stage / usd_path
    _check_meshes(urdf, usd_path)
    apply_world_link_rule(urdf, usd_path)
    apply_drives(usd_path, actuation=drives)
    apply_contact(usd_path, contact)
    if sensor_list is not None:
        apply_sensors(usd_path, sensor_list)
    return usd_path.relative_to(stage)
