"""Write actuation.toml drives as gz-sim model plugins on the parsed SDF."""

import math
import xml.etree.ElementTree as ET

from asset_converter.convert import ConvertError
from asset_converter.ir.model import Drive
from asset_converter.loss_report import LossReport


_POSITION = ("gz-sim-joint-position-controller-system", "gz::sim::systems::JointPositionController")
_VELOCITY = ("gz-sim-joint-controller-system", "gz::sim::systems::JointController")
_EFFORT = ("gz-sim-apply-joint-force-system", "gz::sim::systems::ApplyJointForce")
_DRIVE_SYSTEMS = {_POSITION[1], _VELOCITY[1], _EFFORT[1]}


def add_joint_plugin(
    model: ET.Element, filename: str, name: str, joint: str, params: dict,
) -> None:
    """Attach a drive to an existing movable joint, respecting its SDF effort limit."""
    target = next((node for node in model.findall("joint") if node.get("name") == joint), None)
    if target is None:
        raise ConvertError(f"joint {joint!r} is missing from the parsed SDF model or was reduced")
    if target.get("type") == "fixed":
        raise ConvertError(f"cannot drive fixed joint {joint!r}")
    for existing in model.findall("plugin"):
        if existing.get("name") in _DRIVE_SYSTEMS and any(
            (node.text or "").strip() == joint for node in existing.findall("joint_name")
        ):
            raise ConvertError(f"joint {joint!r} already has a drive plugin")

    plugin = ET.Element("plugin", filename=filename, name=name)
    ET.SubElement(plugin, "joint_name").text = joint
    for key, value in params.items():
        ET.SubElement(plugin, key).text = str(value)
    if name in (_POSITION[1], _VELOCITY[1]):
        # sdformat may serialize an unspecified effort limit as positive infinity.
        raw = target.findtext("axis/limit/effort", "inf")
        try:
            limit = float(raw)
        except ValueError as exc:
            raise ConvertError(f"joint {joint!r} effort must be numeric, got {raw!r}") from exc
        if math.isnan(limit) or limit < 0:
            raise ConvertError(f"joint {joint!r} effort must be non-negative, got {raw!r}")
        if math.isfinite(limit):
            ET.SubElement(plugin, "cmd_min").text = str(-limit)
            ET.SubElement(plugin, "cmd_max").text = str(limit)
    model.append(plugin)


def write_drives(model: ET.Element, drives: dict[str, Drive], report: LossReport) -> None:
    for joint, drive in drives.items():
        for field in ("armature_kgm2", "velocity_tau_s"):
            if field in drive.extras:
                report.register(
                    kind="joint", name=joint, field=f"extras.{field}", value=drive.extras[field],
                    status="unsupported", reason="no-official-sdf-element",
                )
        if drive.mode == "position":
            add_joint_plugin(model, *_POSITION, joint, {
                "p_gain": drive.kp_Nm_rad, "i_gain": 0, "d_gain": drive.kd_Nms_rad,
            })
        elif drive.mode == "velocity":
            add_joint_plugin(model, *_VELOCITY, joint, {
                "use_force_commands": "true", "p_gain": drive.kv_Nms_rad,
                "i_gain": 0, "d_gain": 0,
            })
        elif drive.mode == "effort":
            add_joint_plugin(model, *_EFFORT, joint, {})
