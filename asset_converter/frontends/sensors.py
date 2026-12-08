"""Read ``config/sensors.toml`` into IR ``Sensor`` objects (asset_converter#101).

Format (decided in sim_asset#100, per-type fields in sim_asset#102-#106)::

    schema_version = "1.0"

    [[sensor]]
    name = "front_cam"          # unique, non-empty
    type = "camera"             # camera | depth_camera | 2d_lidar | 3d_lidar | imu
    link = "camera_link"        # URDF link name
    update_rate_hz = 30         # finite, > 0; whole Hz for lidar
    width_px = 640              # per-type required fields, see _FIELDS
    ...
    [sensor.extras]             # optional, free, never checked

Everything is SI (rad, m, Hz); unit changes for a target happen in the
writer, not here. Per-type fields land in ``Sensor.spec`` (typed, validated
here), the free block in ``Sensor.extras``. Every problem is collected and
reported at once, each naming its field; nothing is returned on error.
The checks mirror sim_asset's ``script/sim_check/checks_config.py``.
"""

from __future__ import annotations

import math
import re
import tomllib
from pathlib import Path
from typing import Collection

from asset_converter.ir.errors import IRError
from asset_converter.ir.model import SENSOR_TYPES, Sensor

SUPPORTED_MAJOR = 1
_SCHEMA = re.compile(r"^(\d+)\.(\d+)$")
_EPS = 1e-9
_COMMON = ("name", "type", "link", "update_rate_hz")
_TOP_KEYS = {"schema_version", "sensor"}

_CAM_INT = ("width_px", "height_px")
_CAM_REAL = ("horizontal_fov_rad", "clip_near_m", "clip_far_m")
_L2_REAL = ("min_angle_rad", "max_angle_rad", "range_min_m", "range_max_m")
# type -> (integer fields, real fields), required beyond the common ones.
_FIELDS = {
    "camera": (_CAM_INT, _CAM_REAL),
    "depth_camera": (_CAM_INT, _CAM_REAL + ("depth_min_m", "depth_max_m")),
    "2d_lidar": (("samples",), _L2_REAL),
    "3d_lidar": (
        ("samples", "channels"),
        _L2_REAL + ("vertical_min_angle_rad", "vertical_max_angle_rad"),
    ),
    "imu": ((), ()),
}


class SensorsError(ValueError):
    """Invalid sensors.toml or sensors that do not fit the model."""


def format_errors(label: object, errors: list[str]) -> str:
    return f"{label}: {len(errors)} error(s):\n  " + "\n  ".join(errors)


def _is_num(v) -> bool:
    return isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)


def _real(entry, key, where, errors):
    if key not in entry:
        errors.append(f"{where}.{key}: missing")
    elif not _is_num(entry[key]):
        errors.append(f"{where}.{key}: must be a finite number, got {entry[key]!r}")
    else:
        return float(entry[key])
    return None


def _posint(entry, key, where, errors):
    if key not in entry:
        errors.append(f"{where}.{key}: missing")
    else:
        v = entry[key]
        if not isinstance(v, int) or isinstance(v, bool) or v <= 0:
            errors.append(f"{where}.{key}: must be a positive integer, got {v!r}")
        else:
            return v
    return None


def _check_schema(data, errors):
    if "schema_version" not in data:
        errors.append("schema_version: missing")
        return
    v = data["schema_version"]
    m = _SCHEMA.match(v) if isinstance(v, str) else None
    if m is None:
        errors.append(f'schema_version: must be a major.minor string like "1.0", got {v!r}')
    elif int(m.group(1)) != SUPPORTED_MAJOR:
        errors.append(
            f"schema_version: major {m.group(1)} is not supported "
            f"(only major {SUPPORTED_MAJOR})"
        )


def _check_ranges(kind, v, where, errors):
    def lt(a, b):
        if v.get(a) is not None and v.get(b) is not None and not v[a] < v[b]:
            errors.append(f"{where}: {a} must be < {b}, got {v[a]} and {v[b]}")

    if kind in ("camera", "depth_camera"):
        f = v["horizontal_fov_rad"]
        if f is not None and not 0 < f < math.pi:
            errors.append(f"{where}.horizontal_fov_rad: must be in (0, pi), got {f}")
        if v["clip_near_m"] is not None and not v["clip_near_m"] > 0:
            errors.append(f"{where}.clip_near_m: must be > 0, got {v['clip_near_m']}")
        lt("clip_near_m", "clip_far_m")
        if kind == "depth_camera":
            if v["depth_min_m"] is not None and v["depth_min_m"] < 0:
                errors.append(f"{where}.depth_min_m: must be >= 0, got {v['depth_min_m']}")
            lt("depth_min_m", "depth_max_m")
    if kind in ("2d_lidar", "3d_lidar"):
        lt("min_angle_rad", "max_angle_rad")
        a, b = v["min_angle_rad"], v["max_angle_rad"]
        if a is not None and b is not None and b - a > 2 * math.pi + _EPS:
            errors.append(
                f"{where}: max_angle_rad - min_angle_rad must be <= 2*pi, got {b - a}"
            )
        if v["range_min_m"] is not None and v["range_min_m"] < 0:
            errors.append(f"{where}.range_min_m: must be >= 0, got {v['range_min_m']}")
        lt("range_min_m", "range_max_m")
    if kind == "3d_lidar":
        lt("vertical_min_angle_rad", "vertical_max_angle_rad")
        for k in ("vertical_min_angle_rad", "vertical_max_angle_rad"):
            if v[k] is not None and abs(v[k]) > math.pi / 2 + _EPS:
                errors.append(f"{where}.{k}: must be in [-pi/2, pi/2], got {v[k]}")


def _parse_entry(i, entry, links, seen, errors):
    name = entry.get("name")
    where = f"sensor[{i}]" + (f" {name!r}" if isinstance(name, str) and name else "")
    n_before = len(errors)

    if not isinstance(name, str) or not name:
        errors.append(f"{where}.name: must be a non-empty string")
    elif name in seen:
        errors.append(f"{where}: duplicate name {name!r}")
    else:
        seen.add(name)

    link = entry.get("link")
    if not isinstance(link, str) or not link:
        errors.append(f"{where}.link: must be a non-empty string")
    elif links is not None and link not in links:
        errors.append(f"{where}.link: {link!r} is not a link of the URDF")

    kind = entry.get("type")
    if kind not in SENSOR_TYPES:
        errors.append(f"{where}.type: must be one of {SENSOR_TYPES}, got {kind!r}")
        allowed = set(_COMMON) | {"extras"}
    else:
        ints, reals = _FIELDS[kind]
        allowed = set(_COMMON) | set(ints) | set(reals) | {"extras"}
    for key in sorted(set(entry) - allowed):
        errors.append(f"{where}.{key}: unknown field")
    if "extras" in entry and not isinstance(entry["extras"], dict):
        errors.append(f"{where}.extras: must be a table")
    if kind not in SENSOR_TYPES:
        return None

    rate = _real(entry, "update_rate_hz", where, errors)
    if rate is not None:
        if rate <= 0:
            errors.append(f"{where}.update_rate_hz: must be > 0, got {rate}")
        elif kind in ("2d_lidar", "3d_lidar") and not rate.is_integer():
            errors.append(f"{where}.update_rate_hz: must be an integer for lidar, got {rate}")
    spec = {}
    for key in ints:
        spec[key] = _posint(entry, key, where, errors)
    for key in reals:
        spec[key] = _real(entry, key, where, errors)
    _check_ranges(kind, spec, where, errors)
    if len(errors) > n_before:
        return None
    try:
        return Sensor(
            name, kind, link, rate, extras=entry.get("extras", {}), spec=spec
        )
    except IRError as e:  # pragma: no cover - the checks above cover the IR's
        errors.append(f"{where}.{e.field}: {e.message}")
        return None


def load_sensors(
    path: str | Path, links: Collection[str] | None = None
) -> tuple[Sensor, ...]:
    """Parse and validate sensors.toml -> sensors in file order.

    ``links`` is the set of URDF link names; when given, every sensor's link
    must be in it. Raises SensorsError listing every problem.
    """
    try:
        with open(path, "rb") as f:
            data = tomllib.load(f)
    except OSError as e:
        raise SensorsError(f"cannot read {path}: {e}") from e
    except tomllib.TOMLDecodeError as e:
        raise SensorsError(f"{path}: invalid TOML: {e}") from e

    errors: list[str] = []
    _check_schema(data, errors)
    for key in sorted(set(data) - _TOP_KEYS):
        errors.append(f"{key}: unknown field")
    entries = data.get("sensor", [])
    result = []
    if not isinstance(entries, list) or not all(isinstance(x, dict) for x in entries):
        errors.append("sensor: must be an array of tables ([[sensor]])")
    elif not entries:
        errors.append("no [[sensor]] (do not ship a sensors.toml without sensors)")
    else:
        seen: set[str] = set()
        for i, entry in enumerate(entries):
            sensor = _parse_entry(i, entry, links, seen, errors)
            if sensor is not None:
                result.append(sensor)
    if errors:
        raise SensorsError(format_errors(path, errors))
    return tuple(result)
