"""Write IR sensors into converter output (asset_converter#101).

Dispatches each ``Sensor`` to its writer (camera, depth_camera, lidar, imu)
and authors it as a child of its link prim, in the layer that defines that
link prim (Payload/Geometry.usda for urdf-usd-converter output; the layer is
not in the stage's local layer stack, so the edit target is built from the
prim index node, as in drive.py). Nothing is saved unless every sensor was
authored, so a failure leaves the files untouched.

Units: the IR is SI (rad); the lidar writers take degrees, so angles are
converted here (rounded to 1e-9 deg so that e.g. +-pi gives exactly +-180).
The camera and IMU writers take SI as is. ``update_rate_hz`` is the lidar
scan rate; the camera, depth camera and IMU writers have no rate to write
and ignore it, as does ``depth_min_m`` / ``depth_max_m`` (see
depth_camera.py). Sensor poses are the writers' defaults (the link frame; the
camera looks along link +X, SDF convention).

Links are matched by URDF name via ``displayName`` (the converter sanitizes
prim names), among Xform prims; when several match, the one with
RigidBodyAPI wins.
"""

from __future__ import annotations

import math
from pathlib import Path
from typing import Iterable

from pxr import Sdf, Tf, Usd, UsdGeom, UsdPhysics

from asset_converter.frontends.sensors import SensorsError, format_errors
from asset_converter.ir.model import Sensor
from asset_converter.sensors.camera import author_camera
from asset_converter.sensors.depth_camera import author_depth_camera
from asset_converter.sensors.imu import author_imu
from asset_converter.sensors.lidar import author_lidar_2d, author_lidar_3d

_FULL_TURN_TOL_RAD = 1e-6


def _deg(rad: float) -> float:
    return round(math.degrees(rad), 9)


def _link_name(prim: Usd.Prim) -> str:
    return prim.GetDisplayName() or prim.GetName()


def _find_links(stage: Usd.Stage) -> dict[str, list[Usd.Prim]]:
    links: dict[str, list[Usd.Prim]] = {}
    for prim in stage.Traverse():
        if prim.IsA(UsdGeom.Xform):
            links.setdefault(_link_name(prim), []).append(prim)
    return links


def _resolve_link(links, sensor: Sensor) -> Usd.Prim:
    found = links.get(sensor.link, [])
    if len(found) > 1:
        found = [p for p in found if p.HasAPI(UsdPhysics.RigidBodyAPI)]
    if len(found) != 1:
        raise SensorsError(
            f"sensor {sensor.name!r}: link {sensor.link!r} "
            + ("not found" if not found else "is ambiguous")
            + " in the USD"
        )
    return found[0]


def _defining_target(prim: Usd.Prim) -> Usd.EditTarget:
    for spec in prim.GetPrimStack():
        if spec.specifier == Sdf.SpecifierDef:
            layer = spec.layer
            break
    else:
        raise SensorsError(f"{prim.GetPath()}: no defining spec")
    stage = prim.GetStage()
    if layer in stage.GetLayerStack():
        return Usd.EditTarget(layer)
    for node in prim.GetPrimIndex().rootNode.children:
        if layer in node.layerStack.layers:
            return Usd.EditTarget(layer, node)
    raise SensorsError(f"{prim.GetPath()}: cannot target layer {layer.identifier}")


def _lidar_angles(spec) -> tuple[float, float]:
    lo, hi = _deg(spec["min_angle_rad"]), _deg(spec["max_angle_rad"])
    if abs(spec["max_angle_rad"] - spec["min_angle_rad"] - 2 * math.pi) < _FULL_TURN_TOL_RAD:
        hi = lo + 360.0  # full turn: absorb float rounding, the writer wants 360
    return lo, hi


def _author(stage: Usd.Stage, link: Usd.Prim, sensor: Sensor) -> Usd.Prim:
    spec = sensor.spec
    try:
        if sensor.type in ("camera", "depth_camera"):
            args = (
                stage, link.GetPath(), sensor.name, spec["width_px"],
                spec["height_px"], spec["horizontal_fov_rad"],
                spec["clip_near_m"], spec["clip_far_m"],
            )
            write = author_camera if sensor.type == "camera" else author_depth_camera
            return write(*args)
        if sensor.type == "imu":
            return author_imu(stage, link.GetPath(), sensor.name)
        lo, hi = _lidar_angles(spec)
        common = dict(
            samples=spec["samples"], scan_rate_hz=sensor.update_rate_hz,
            min_angle_deg=lo, max_angle_deg=hi,
            range_min_m=spec["range_min_m"], range_max_m=spec["range_max_m"],
        )
        path = link.GetPath().AppendChild(sensor.name)
        if sensor.type == "2d_lidar":
            return author_lidar_2d(stage, path, **common)
        return author_lidar_3d(
            stage, path, channels=spec["channels"],
            vertical_min_angle_deg=_deg(spec["vertical_min_angle_rad"]),
            vertical_max_angle_deg=_deg(spec["vertical_max_angle_rad"]),
            **common,
        )
    except KeyError as e:
        raise SensorsError(
            f"sensor {sensor.name!r}: spec field {e.args[0]!r} missing"
        ) from e
    except ValueError as e:  # CameraError, LidarError, ImuError, ...
        raise SensorsError(f"sensor {sensor.name!r}: {e}") from e


def _check_target(stage: Usd.Stage, link: Usd.Prim, sensor: Sensor) -> None:
    if not Sdf.Path.IsValidIdentifier(sensor.name):
        raise SensorsError(
            f"sensor {sensor.name!r}: not a valid prim name "
            "(letters, digits and _, not starting with a digit)"
        )
    path = link.GetPath().AppendChild(sensor.name)
    if stage.GetPrimAtPath(path):
        raise SensorsError(f"sensor {sensor.name!r}: prim {path} already exists")


def apply_sensors(usd_path: str | Path, sensors: Iterable[Sensor]) -> list[str]:
    """Author ``sensors`` into the converter output and save the layers.

    Returns the sensor prim paths in input order. Raises SensorsError (all
    problems found before authoring are listed together) and saves nothing
    on failure.
    """
    sensors = tuple(sensors)
    try:
        stage = Usd.Stage.Open(str(usd_path))
    except Tf.ErrorException as e:
        raise SensorsError(f"cannot open USD {usd_path}") from e

    links = _find_links(stage)
    errors, targets = [], []
    for sensor in sensors:
        try:
            link = _resolve_link(links, sensor)
            _check_target(stage, link, sensor)
            targets.append(link)
        except SensorsError as e:
            errors.append(str(e))
    if errors:
        raise SensorsError(format_errors(usd_path, errors))

    paths = []
    for sensor, link in zip(sensors, targets):
        with Usd.EditContext(stage, _defining_target(link)):
            prim = _author(stage, link, sensor)
        paths.append(str(prim.GetPath()))
    for layer in stage.GetUsedLayers():
        if layer.dirty and not layer.anonymous:
            layer.Save()
    return paths
