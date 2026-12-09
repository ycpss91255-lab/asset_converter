"""Expand model inputs and load backend-neutral URDF and TOML data."""

from __future__ import annotations

import xml.etree.ElementTree as ET
from dataclasses import dataclass
from pathlib import Path
from typing import Mapping

from asset_converter.contact import ModelContact, load_model_contact
from asset_converter.errors import ConvertError
from asset_converter.frontends.actuation import load_actuation
from asset_converter.frontends.sensors import load_sensors
from asset_converter.frontends.urdf import model_input, parse_robot
from asset_converter.ir.model import Drive, Robot, Sensor
from asset_converter.preflight import PreflightError, check_urdf
from asset_converter.validation import check_joint_values


@dataclass
class ModelInput:
    urdf: Path
    packages: Mapping[str, str | Path] | None
    robot: Robot
    source_xml: ET.Element  # importer extensions and verbatim URDF attribute values
    contact: ModelContact

    @property
    def drives(self) -> Mapping[str, Drive] | None:
        # No actuation TOML selects the Isaac writer's URDF-derived defaults.
        return self.robot.drives or None

    @property
    def sensors(self) -> tuple[Sensor, ...] | None:
        return self.robot.sensors or None


def load_model(target, urdf, packages, contact=None, actuation=None, sensors=None,
               *, sensor_root=None, skip_unit_check=False) -> ModelInput:
    try:
        root = check_urdf(urdf, packages, target=target, skip_unit_check=skip_unit_check)
    except PreflightError as exc:
        if target == "gazebo":
            raise ConvertError(str(exc)) from exc
        raise
    # Keep the first diagnostic stable when several input files are invalid.
    if target == "mujoco" and root.tag != "robot":
        raise ValueError(f"{urdf}: expected a URDF <robot> root")
    if target != "mujoco":
        contact = load_model_contact(contact, root)
    drives = load_actuation(actuation, root) if actuation is not None else None
    check_joint_values(root, drives)
    sensor_list = None
    if sensors is not None:
        links = root.findall("link") if target == "mujoco" else root.iter("link")
        sensor_list = load_sensors(sensors, {link.get("name") for link in links},
                                   sensor_root=sensor_root)
    if target == "mujoco":
        contact = load_model_contact(contact, root)
    robot = parse_robot(root, urdf, drives=drives, sensors=sensor_list)
    return ModelInput(urdf, packages, robot, root, contact)
