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

import json
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Mapping

# The converter registers the Newton schemas before USD first uses its registry.
from urdf_usd_converter import Converter
from pxr import Tf, Usd, UsdGeom

from asset_converter.collision_report import report_collision_losses
from asset_converter.collision_usd import apply_mesh_approximations
from asset_converter.contact import load_model_contact
from asset_converter.contact_usd import apply_contact
from asset_converter.errors import ConvertError
from asset_converter.drive import apply_drives
from asset_converter.loss_report import LossReport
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


def _convert_asset(urdf, stage, ros_packages) -> Path:
    converter = Converter(ros_packages=ros_packages)
    try:
        asset = converter.convert(str(urdf), str(stage))
    except (ValueError, Tf.ErrorException) as e:
        raise ConvertError(f"cannot convert {urdf}: {e}") from e
    return Path(asset.path)


def _convert_with_new_registry(urdf, stage, ros_packages) -> Path:
    # A caller may already have opened a stage without the Newton schemas.
    # Only the upstream converter needs a fresh process in that case.
    # Keep its result separate from any diagnostics written by native USD code.
    with tempfile.TemporaryDirectory(dir=stage.parent) as tmp:
        reply = Path(tmp) / "result"
        result = subprocess.run(
            [sys.executable, "-m", "asset_converter.backends.isaac.model", str(urdf), str(stage), str(reply)],
            input=json.dumps(ros_packages), text=True,
        )
        if not reply.is_file():
            raise ConvertError(
                f"cannot convert {urdf}: worker exited {result.returncode} without a result"
            )
        message = reply.read_text(encoding="utf-8")
        if result.returncode:
            raise ConvertError(message)
        return Path(message)


def _register_depth_losses(report: LossReport, sensors) -> None:
    for sensor in sensors:
        if sensor.type != "depth_camera":
            continue
        for field in ("depth_min_m", "depth_max_m"):
            report.register(
                kind="sensor", name=sensor.name, field=field, value=sensor.spec[field],
                status="unsupported",
                reason=("depthSensor:min/maxDistance is disparity post-processing and has "
                        "no effect on ideal depth; clippingRange is render clipping"),
            )


def write_model(model, stage, report):
    return convert_into(model.urdf, stage, model.packages, model.contact,
                        model.drives, model.sensors, report)


def convert_into(urdf, stage, packages, contact, drives, sensor_list, report: LossReport) -> Path:
    """Convert and post-process inside ``stage``; returns the usda path
    relative to it."""
    ros_packages = _ros_packages(packages, urdf.parent)
    if Usd.SchemaRegistry().FindAppliedAPIPrimDefinition("NewtonSceneAPI") is None:
        usd_path = _convert_with_new_registry(urdf, stage, ros_packages)
    else:
        usd_path = _convert_asset(urdf, stage, ros_packages)
    if not usd_path.is_absolute():
        usd_path = stage / usd_path
    _check_meshes(urdf, usd_path)
    apply_world_link_rule(urdf, usd_path)
    apply_drives(usd_path, actuation=drives)
    contact = load_model_contact(contact, urdf)
    apply_mesh_approximations(usd_path, contact.collisions)
    report_collision_losses(contact.collisions, report, urdf.parent, packages)
    apply_contact(usd_path, contact.friction)
    if sensor_list is not None:
        apply_sensors(usd_path, sensor_list)
        _register_depth_losses(report, sensor_list)
    return usd_path.relative_to(stage)


if __name__ == "__main__":
    urdf, stage, reply = sys.argv[1:]
    try:
        usd_path = _convert_asset(urdf, stage, json.load(sys.stdin))
    except (ValueError, OSError) as e:
        Path(reply).write_text(str(e), encoding="utf-8")
        sys.exit(1)
    Path(reply).write_text(str(usd_path), encoding="utf-8")
