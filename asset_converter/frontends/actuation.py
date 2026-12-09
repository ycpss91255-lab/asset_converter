"""Parse ``config/actuation.toml`` into IR ``Drive`` objects (asset_converter#100).

Format (sim_asset#100)::

    schema_version = "1.0"

    [[joint]]
    joint = "wheel_left_joint"   # URDF joint name, at most once
    mode = "velocity"            # velocity | position | effort | passive
    kv_Nms_rad = 0.5             # only the gains the mode takes (see ir.Drive)

    [joint.extras]               # optional, not checked

Every problem is collected and raised at once, each naming its field
(``joint[2].kv_Nms_rad: ...``). With ``urdf`` the joints are also checked
against the URDF: unknown, fixed and mimic joints are errors. Non-fixed
joints with no entry are passive (sim_asset#100); that default is applied by
the writer, not here.
"""

from __future__ import annotations

import tomllib
import xml.etree.ElementTree as ET
from pathlib import Path

from asset_converter.ir.errors import IRError
from asset_converter.ir.model import DRIVE_MODES, Drive

SCHEMA_VERSION = "1.0"

_TOP_KEYS = {"schema_version", "joint"}
_GAINS = ("kv_Nms_rad", "kp_Nm_rad", "kd_Nms_rad")
_REQUIRED = {
    "velocity": ("kv_Nms_rad",),
    "position": ("kp_Nm_rad", "kd_Nms_rad"),
    "effort": (),
    "passive": (),
}
_BASE_KEYS = {"joint", "mode", "extras"}


class ActuationError(ValueError):
    """Invalid actuation.toml (all problems listed)."""


def _format(path: object, errors: list[str]) -> str:
    return f"{path}: {len(errors)} error(s):\n  " + "\n  ".join(errors)


def _urdf_joints(urdf: str | Path | ET.Element) -> dict[str, tuple[str, bool]]:
    """{joint name: (type, has mimic)} from the URDF."""
    try:
        root = urdf if isinstance(urdf, ET.Element) else ET.parse(urdf).getroot()
    except (OSError, ET.ParseError) as e:
        raise ActuationError(f"cannot read URDF {urdf}: {e}") from e
    return {
        j.get("name", ""): (j.get("type", ""), j.find("mimic") is not None)
        for j in root.iter("joint")
    }


def load_actuation(
    path: str | Path, urdf: str | Path | ET.Element | None = None
) -> dict[str, Drive]:
    """Parse and validate actuation.toml -> {URDF joint name: Drive}.

    Raises ActuationError listing every problem, each naming its field.
    """
    errors: list[str] = []
    try:
        with open(path, "rb") as f:
            data = tomllib.load(f)
    except OSError as e:
        raise ActuationError(f"cannot read {path}: {e}") from e
    except tomllib.TOMLDecodeError as e:
        raise ActuationError(f"{path}: invalid TOML: {e}") from e

    if "schema_version" not in data:
        errors.append("schema_version: missing")
    elif data["schema_version"] != SCHEMA_VERSION:
        errors.append(
            f"schema_version: must be {SCHEMA_VERSION!r}, "
            f"got {data['schema_version']!r}"
        )
    for key in sorted(set(data) - _TOP_KEYS):
        errors.append(f"{key}: unknown field")

    entries = data.get("joint", [])
    drives: dict[str, Drive] = {}
    if not isinstance(entries, list) or not all(isinstance(e, dict) for e in entries):
        errors.append("joint: must be an array of tables ([[joint]])")
        raise ActuationError(_format(path, errors))
    if not entries:
        errors.append("joint: no [[joint]] entries (omit the file instead)")

    joints = _urdf_joints(urdf) if urdf is not None else None
    positions: dict[str, int] = {}
    for i, entry in enumerate(entries):
        where = f"joint[{i}]"
        name = entry.get("joint")
        if "joint" not in entry:
            errors.append(f"{where}.joint: missing")
            name = None
        elif not isinstance(name, str) or not name:
            errors.append(f"{where}.joint: must be a non-empty string")
            name = None
        elif name in positions:
            errors.append(f"{where}.joint: duplicate joint {name!r}")
            name = None
        else:
            positions[name] = i
            if joints is not None:
                if name not in joints:
                    errors.append(f"{where}.joint: no joint {name!r} in the URDF")
                elif joints[name][0] == "fixed":
                    errors.append(f"{where}.joint: {name!r} is a fixed joint")
                elif joints[name][1]:
                    errors.append(f"{where}.joint: {name!r} is a mimic joint")

        extras = entry.get("extras", {})
        if not isinstance(extras, dict):
            errors.append(f"{where}.extras: must be a table")
            extras = {}

        mode = entry.get("mode")
        if "mode" not in entry:
            errors.append(f"{where}.mode: missing")
            mode = None
        elif mode not in DRIVE_MODES:
            errors.append(f"{where}.mode: must be one of {DRIVE_MODES}, got {mode!r}")
            mode = None
        for key in sorted(set(entry) - _BASE_KEYS - set(_GAINS)):
            errors.append(f"{where}.{key}: unknown field")
        if mode is None:
            continue

        start = len(errors)
        gains = {}
        for key in _GAINS:
            if key in entry and key not in _REQUIRED[mode]:
                errors.append(f"{where}.{key}: not allowed for mode {mode!r}")
            elif key in _REQUIRED[mode]:
                if key not in entry:
                    errors.append(f"{where}.{key}: missing")
                else:
                    gains[key] = entry[key]
        if len(errors) > start or len(gains) != len(_REQUIRED[mode]):
            continue
        try:
            drive = Drive(mode, extras=extras, **gains)
        except IRError as e:
            errors.append(f"{where}.{e.field}: {e.message}")
        else:
            if name is not None:
                drives[name] = drive

    if errors:
        raise ActuationError(_format(path, errors))
    return drives
