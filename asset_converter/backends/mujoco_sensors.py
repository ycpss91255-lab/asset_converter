"""Map camera optics and planar lidar scans to native MJCF elements."""

import math
import xml.etree.ElementTree as ET

from asset_converter.convert import ConvertError
from asset_converter.ir.model import Sensor
from asset_converter.loss_report import LossReport
from asset_converter.world_link import WORLD_LINK_NAME


_MAX_RAYS = 1800
_UNMAPPED = {
    "clip_near_m": "MJCF clipping planes are global to the model",
    "clip_far_m": "MJCF clipping planes are global to the model",
    "depth_min_m": "MJCF cameras have no per-camera depth range",
    "depth_max_m": "MJCF cameras have no per-camera depth range",
    "range_min_m": "MJCF rangefinders have no minimum distance and return -1 on a miss",
}


def check_sensors(sensors: tuple[Sensor, ...], report: LossReport) -> None:
    """Reject unsupported scans before import and record unmapped input fields."""
    for sensor in sensors:
        if sensor.type == "imu":
            continue
        if sensor.type == "3d_lidar":
            raise ConvertError(
                f"UNSUPPORTED 3d_lidar {sensor.name!r}: MJCF has no multi-channel lidar; "
                "compiling individual rays scales quadratically (280 s for 1800 x 16 rays)\n"
                "Benchmark: https://github.com/ycpss91255-lab/asset_converter/issues/144"
            )
        if sensor.type == "2d_lidar":
            samples = sensor.spec["samples"]
            if samples > _MAX_RAYS:
                raise ConvertError(f"2d_lidar {sensor.name!r} has {samples} rays, maximum {_MAX_RAYS}")
            span = sensor.spec["max_angle_rad"] - sensor.spec["min_angle_rad"]
            step = math.tau / samples
            if not math.tau - step < span < math.tau + step:
                raise ConvertError(f"2d_lidar {sensor.name!r} requires a full turn, got {span} rad")
            rate_reason = "MJCF computes rangefinder readings every physics step"
        else:
            rate_reason = "the application controls the camera rendering rate"
        report.register(kind="sensor", name=sensor.name, field="update_rate_hz",
                        value=sensor.update_rate_hz, status="unsupported", reason=rate_reason)
        for field, reason in _UNMAPPED.items():
            if field in sensor.spec:
                report.register(kind="sensor", name=sensor.name, field=field,
                                value=sensor.spec[field], status="unsupported", reason=reason)


def _write_camera(body: ET.Element, sensor: Sensor) -> None:
    spec = sensor.spec
    width, height = spec["width_px"], spec["height_px"]
    fovy = 2 * math.atan(math.tan(spec["horizontal_fov_rad"] / 2) * height / width)
    # Camera -Z looks along link +X, and image up (+Y) points along link +Z.
    # MJCF camera fovy is always in degrees, even with compiler angle="radian".
    ET.SubElement(body, "camera", name=sensor.name, quat="0.5 0.5 -0.5 -0.5",
                  resolution=f"{width} {height}", fovy=str(math.degrees(fovy)))


def _write_lidar(body: ET.Element, section: ET.Element, sensor: Sensor, sep: str) -> None:
    count = sensor.spec["samples"]
    replicate = ET.SubElement(body, "replicate", count=str(count), sep=sep,
                              euler=f"0 0 {math.tau / count}")
    # Site +Z is the ray direction in the link's XY plane before replication.
    minimum = sensor.spec["min_angle_rad"]
    ET.SubElement(replicate, "site", name=sensor.name,
                  zaxis=f"{math.cos(minimum)} {math.sin(minimum)} 0")
    width = len(str(count))  # MJCF pads replicate indices to the width of count.
    for i in range(count):
        ray = f"{sensor.name}{sep}{i:0{width}d}"
        ET.SubElement(section, "rangefinder", name=ray, site=ray,
                      cutoff=str(sensor.spec["range_max_m"]))


def write_optical_sensors(model: ET.Element, sensors: tuple[Sensor, ...]) -> None:
    """Attach cameras and replicated rangefinder sites at their URDF link origins."""
    bodies = {body.get("name"): body for body in model.iterfind("./worldbody//body")}
    bodies[WORLD_LINK_NAME] = model.find("worldbody")
    section = model.find("sensor")
    names = {sensor.name for sensor in sensors}
    for sensor in sensors:
        if sensor.type == "imu":
            continue  # Already present in the imported spec.
        body = bodies.get(sensor.link)
        if body is None:
            raise ConvertError(f"missing imported link {sensor.link!r} for sensor {sensor.name!r}")
        if sensor.type == "2d_lidar":
            if section is None:
                section = ET.SubElement(model, "sensor")
            # Leave configured site names available, e.g. an IMU called scan_0.
            sep = "_"
            while any(name.startswith(sensor.name + sep) for name in names):
                sep += "_"
            _write_lidar(body, section, sensor, sep)
        else:
            _write_camera(body, sensor)
