"""Model backend dispatch, input validation and staged output publication."""

from __future__ import annotations

import fcntl
import json
import math
import os
import shutil
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET
from contextlib import ExitStack, contextmanager
from pathlib import Path
from typing import Iterator, Mapping

from asset_converter.contact import load_contact
from asset_converter.frontends.actuation import load_actuation
from asset_converter.frontends.sensors import load_sensors
from asset_converter.ir.model import Drive
from asset_converter.loss_report import LossReport
from asset_converter.preflight import PreflightError, check_urdf


class ConvertError(ValueError):
    """Conversion failed or silently lost geometry."""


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


def _publish(stage: Path, out: Path) -> None:
    """Move the finished staging tree to ``out``.

    A missing ``out`` is replaced by the stage in one rename. An existing
    ``out`` keeps unrelated entries. If a merge fails, restore overwritten
    files and remove entries created by this publish.
    """
    with ExitStack() as cleanup:
        # A failed publish must not undo another publisher's writes.
        parent = os.open(out.parent, os.O_RDONLY | os.O_DIRECTORY)
        cleanup.callback(os.close, parent)
        fcntl.flock(parent, fcntl.LOCK_EX)
        if not out.exists():
            stage.replace(out)
            return

        with ExitStack() as rollback:
            for src in sorted(stage.rglob("*")):
                dst = out / src.relative_to(stage)
                if src.is_dir():
                    if not dst.is_dir():
                        dst.mkdir()
                        rollback.callback(dst.rmdir)
                    continue
                if dst.is_dir():
                    raise IsADirectoryError(f"expected a file at {dst}")
                if not os.path.lexists(dst):
                    rollback.callback(dst.unlink, missing_ok=True)
                    shutil.move(src, dst)
                    continue

                # Keep the old file readable until its replacement is ready,
                # including when the output is on a separate mount.
                tmp = Path(cleanup.enter_context(tempfile.TemporaryDirectory(dir=dst.parent)))
                backup = tmp / "previous"
                try:
                    os.link(dst, backup, follow_symlinks=False)
                except OSError:
                    shutil.copy2(dst, backup, follow_symlinks=False)
                incoming = tmp / "incoming"
                shutil.move(src, incoming)
                # A signal can interrupt us immediately after the rename.
                rollback.callback(backup.replace, dst)
                incoming.replace(dst)
            rollback.pop_all()


@contextmanager
def _model_input(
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


def convert_urdf(
    urdf_path: str | Path,
    out_dir: str | Path,
    packages: Mapping[str, str | Path] | None = None,
    contact: str | Path | None = None,
    actuation: str | Path | None = None,
    sensors: str | Path | None = None,
    *,
    xacro_args: Mapping[str, str] | None = None,
    variants: str | Path | None = None,
    strict: bool = False,
) -> Path:
    """Convert a URDF or xacro model and return the root usda path.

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
        variants=variants, strict=strict, xacro_args=xacro_args,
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
    xacro_args: Mapping[str, str] | None = None,
    variants: str | Path | None = None,
    strict: bool = False,
) -> Path:
    """Validate the inputs and publish the selected backend's staged model."""
    if variants is not None and target != "isaac":
        raise ConvertError("--variants requires --target isaac")
    out = Path(out_dir).resolve()
    with _model_input(Path(urdf_path), packages, xacro_args) as (urdf, package_roots):
        return _convert_prepared_model(
            target, urdf, out, package_roots, contact, actuation, sensors, variants, strict,
        )


def _convert_prepared_model(target, urdf, out, packages, contact, actuation, sensors,
                            variants, strict) -> Path:
    if target == "isaac":
        from asset_converter.isaac import convert_into
    elif target == "gazebo":
        from asset_converter.gazebo import convert_into
    elif target == "mujoco":
        from asset_converter.backends.mujoco import convert_prepared_urdf
        return convert_prepared_urdf(urdf, out, packages, contact, actuation, sensors, strict=strict)
    else:
        raise ConvertError(f"unknown conversion target: {target!r}")

    try:
        robot = check_urdf(urdf, packages, target=target)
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
    check_joint_values(robot, drives)
    sensor_list = None
    if sensors is not None:
        links = {e.get("name") for e in robot.iter("link")}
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
