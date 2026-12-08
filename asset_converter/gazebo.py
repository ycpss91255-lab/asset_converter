"""Gazebo conversion backend."""

import shutil
from pathlib import Path

from asset_converter.convert import ConvertError
from asset_converter.loss_report import LossReport


def convert_into(urdf, stage, packages, contact, drives, sensor_list, report: LossReport) -> Path:
    if shutil.which("gz") is None:
        raise ConvertError("Gazebo requires the 'gz' executable on PATH")
    raise ConvertError("Gazebo SDF output is not implemented yet")
