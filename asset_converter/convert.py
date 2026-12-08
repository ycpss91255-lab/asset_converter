"""Model backend dispatch, input validation and staged output publication."""

from __future__ import annotations

import os
import shutil
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Mapping

from asset_converter.contact import load_contact
from asset_converter.frontends.actuation import load_actuation
from asset_converter.frontends.sensors import load_sensors
from asset_converter.loss_report import LossReport
from asset_converter.preflight import PreflightError, check_urdf


class ConvertError(ValueError):
    """Conversion failed or silently lost geometry."""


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
    variants: str | Path | None = None,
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

    ``variants`` is an optional color variant TOML for the Isaac root USD.

    With ``strict=True``, any reported conversion loss raises ConvertError
    before the staged output is published.

    Any failure leaves ``out_dir`` as it was: the work happens in a staging
    dir that is published only when every step succeeded. Files already in
    ``out_dir`` are never deleted (same-named ones are overwritten on success).
    """
    return convert_model(
        "isaac", urdf_path, out_dir, packages, contact, actuation, sensors,
        variants=variants, strict=strict,
    )


def convert_model(
    target: str,
    urdf_path: str | Path,
    out_dir: str | Path,
    packages: Mapping[str, str | Path] | None = None,
    contact: str | Path | None = None,
    actuation: str | Path | None = None,
    sensors: str | Path | None = None,
    *,
    variants: str | Path | None = None,
    strict: bool = False,
) -> Path:
    """Validate the inputs and publish the selected backend's staged model."""
    if variants is not None and target != "isaac":
        raise ConvertError("--variants requires --target isaac")
    if target == "isaac":
        from asset_converter.isaac import convert_into
    elif target == "gazebo":
        from asset_converter.gazebo import convert_into
    else:
        raise ConvertError(f"unknown conversion target: {target!r}")

    urdf = Path(urdf_path).resolve()
    out = Path(out_dir).resolve()
    try:
        check_urdf(urdf, packages, target=target)
    except PreflightError as exc:
        # Gazebo reports missing assets as ConvertError at both preflight and
        # bundling time. Isaac callers rely on PreflightError.problems.
        if target == "gazebo":
            raise ConvertError(str(exc)) from exc
        raise
    backend_contact = contact
    if contact is not None:
        if target == "gazebo":
            backend_contact = load_contact(contact, urdf=urdf)
        else:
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
        report = LossReport(target=target)
        rel = convert_into(urdf, stage, packages, backend_contact, drives, sensor_list, report)
        loss_count = report.emit()
        if strict and loss_count:
            raise ConvertError(f"strict conversion failed (reported losses: {loss_count})")
        if variants is not None:
            from asset_converter.color_variants import apply_color_variants
            apply_color_variants(stage / rel, urdf, variants)
        _publish(stage, out)
    finally:
        shutil.rmtree(stage, ignore_errors=True)
    return out / rel
