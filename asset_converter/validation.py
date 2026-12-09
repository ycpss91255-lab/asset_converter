"""Numeric checks shared by the IR and model conversion."""

from __future__ import annotations

import math
import xml.etree.ElementTree as ET
from typing import TYPE_CHECKING, Mapping

from asset_converter.errors import ConvertError
from asset_converter.ir.errors import IRError

if TYPE_CHECKING:
    from asset_converter.ir.model import Drive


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
