"""Expand model inputs and load backend-neutral URDF and TOML data."""

from __future__ import annotations

import json
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET
from contextlib import contextmanager
from dataclasses import dataclass
from pathlib import Path
from typing import Iterator, Mapping

from asset_converter.contact import ModelContact, load_model_contact
from asset_converter.errors import ConvertError
from asset_converter.frontends.actuation import load_actuation
from asset_converter.frontends.sensors import load_sensors
from asset_converter.ir.model import Drive, Sensor
from asset_converter.preflight import PreflightError, check_urdf
from asset_converter.validation import check_joint_values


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


@dataclass
class ModelInput:
    urdf: Path
    packages: Mapping[str, str | Path] | None
    robot: ET.Element
    contact: ModelContact
    drives: Mapping[str, Drive] | None
    sensors: tuple[Sensor, ...] | None


def load_model(target, urdf, packages, contact=None, actuation=None, sensors=None,
               *, skip_unit_check=False) -> ModelInput:
    try:
        robot = check_urdf(urdf, packages, target=target, skip_unit_check=skip_unit_check)
    except PreflightError as exc:
        if target == "gazebo":
            raise ConvertError(str(exc)) from exc
        raise
    # Keep the first diagnostic stable when several input files are invalid.
    if target == "mujoco" and robot.tag != "robot":
        raise ValueError(f"{urdf}: expected a URDF <robot> root")
    if target != "mujoco":
        contact = load_model_contact(contact, robot)
    drives = load_actuation(actuation, urdf) if actuation is not None else None
    check_joint_values(robot, drives)
    sensor_list = None
    if sensors is not None:
        links = robot.findall("link") if target == "mujoco" else robot.iter("link")
        sensor_list = load_sensors(sensors, {link.get("name") for link in links})
    if target == "mujoco":
        contact = load_model_contact(contact, robot)
    return ModelInput(urdf, packages, robot, contact, drives, sensor_list)
