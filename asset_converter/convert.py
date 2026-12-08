"""URDF -> USD conversion wrapper.

Calls urdf-usd-converter with an explicit ``package://`` map, then applies the
world link rule, the URDF-derived drives, the contact friction and the sensors.

The converter only auto-resolves ``package://`` when the URDF sits inside the
package tree, and when a mesh cannot be resolved it logs a warning and emits an
empty Xform (silent degradation, which also drops collision). This wrapper
runs preflight.check_urdf first (PreflightError propagates unchanged), then
compares the meshes referenced by the URDF with the Mesh prims in the output
and raises ConvertError when some are missing (second guard).
"""

from __future__ import annotations

import os
import shutil
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Mapping

from pxr import Tf, Usd, UsdGeom
from urdf_usd_converter import Converter

from asset_converter.contact import apply_contact, load_contact
from asset_converter.drive import apply_drives
from asset_converter.frontends.actuation import load_actuation
from asset_converter.frontends.sensors import load_sensors
from asset_converter.loss_report import LossReport
from asset_converter.preflight import check_urdf
from asset_converter.sensors.apply import apply_sensors
from asset_converter.world_link import apply_world_link_rule


class ConvertError(ValueError):
    """Conversion failed or silently lost geometry."""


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


def _publish(stage: Path, out: Path) -> None:
    """Move the finished staging tree to ``out``.

    A missing ``out`` is replaced by the stage in one rename. An existing
    ``out`` keeps every file it has; only files of the same name are
    overwritten.
    """
    if not out.exists():
        stage.replace(out)
        return
    for src in sorted(stage.rglob("*")):
        dst = out / src.relative_to(stage)
        if src.is_dir():
            dst.mkdir(parents=True, exist_ok=True)
        else:
            dst.parent.mkdir(parents=True, exist_ok=True)
            shutil.move(str(src), str(dst))


def convert_urdf(
    urdf_path: str | Path,
    out_dir: str | Path,
    packages: Mapping[str, str | Path] | None = None,
    contact: str | Path | None = None,
    actuation: str | Path | None = None,
    sensors: str | Path | None = None,
    *,
    strict: bool = False,
) -> Path:
    """Convert a URDF and post-process it. Returns the root usda path.

    ``contact`` is an optional config/contact.toml; every link with a
    collision gets a friction material (1.0 unless the file says otherwise).

    ``actuation`` is an optional config/actuation.toml: listed joints get the
    drive of their mode, every other non-fixed joint is passive (no DriveAPI).
    Without it the URDF-derived drives (#21) are kept.

    ``sensors`` is an optional config/sensors.toml; its sensors are authored
    under their links (SensorsError, before any output, if the file is bad).

    With ``strict=True``, any reported conversion loss raises ConvertError
    before the staged output is published.

    Any failure leaves ``out_dir`` as it was: the work happens in a staging
    dir that is published only when every step succeeded. Files already in
    ``out_dir`` are never deleted (same-named ones are overwritten on success).
    """
    urdf = Path(urdf_path).resolve()
    out = Path(out_dir).resolve()
    # Raises PreflightError (unwrapped) before the converter can silently
    # degrade; relative package paths resolve against the URDF dir.
    check_urdf(urdf, packages)
    if contact is not None:
        load_contact(contact)  # fail on a bad file before converting
    drives = load_actuation(actuation, urdf) if actuation is not None else None
    sensor_list = None
    if sensors is not None:
        links = {e.get("name") for e in ET.parse(str(urdf)).getroot().iter("link")}
        sensor_list = load_sensors(sensors, links)  # likewise
    out.parent.mkdir(parents=True, exist_ok=True)
    # Everything is built in a sibling staging dir and only published when
    # every step succeeded, so a late failure leaves ``out`` as it was.
    stage = Path(tempfile.mkdtemp(prefix=f".{out.name}.", suffix=".tmp", dir=out.parent))
    try:
        # mkdtemp is 0700; a new ``out`` should get the umask default instead.
        umask = os.umask(0)
        os.umask(umask)
        stage.chmod(0o777 & ~umask)
        report = LossReport(target="isaac")
        rel = _convert_into(urdf, stage, packages, contact, drives, sensor_list, report)
        loss_count = report.emit()
        if strict and loss_count:
            raise ConvertError(f"strict conversion failed (reported losses: {loss_count})")
        _publish(stage, out)
    finally:
        shutil.rmtree(stage, ignore_errors=True)
    return out / rel


def _convert_into(
    urdf, stage, packages, contact, drives, sensor_list, report: LossReport,
) -> Path:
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
