"""Preserve URDF sensor mounts and write sensors on their parsed SDF links."""

import math
import xml.etree.ElementTree as ET

from asset_converter.convert import ConvertError
from asset_converter.ir.model import Sensor
from asset_converter.loss_report import LossReport


_SDF_TYPES = {
    "camera": "camera",
    "depth_camera": "depth_camera",
    "2d_lidar": "gpu_lidar",
    "3d_lidar": "gpu_lidar",
    "imu": "imu",
}


def preserve_sensor_mounts(robot: ET.Element, sensors: tuple[Sensor, ...]) -> None:
    mounts = {sensor.link for sensor in sensors}
    # A link and a joint can share a reference. Only reuse a joint's own hint.
    hints = {
        ext.attrib["reference"]: hint
        for ext in robot.findall("gazebo[@reference]")
        for hint in ext.findall("preserveFixedJoint")
    }
    for joint in robot.findall("joint[@type='fixed'][@name]"):
        child = joint.find("child")
        if child is None or child.get("link") not in mounts:
            continue
        name = joint.attrib["name"]
        hint = hints.get(name)
        if hint is None:
            extension = ET.SubElement(robot, "gazebo", reference=name)
            hint = ET.SubElement(extension, "preserveFixedJoint")
        hint.text = "true"


def horizontal_scan_max_angle(minimum: float, maximum: float, samples: int) -> float:
    """Return the inclusive SDF endpoint for a scan specified in radians."""
    if samples <= 0:
        raise ValueError("lidar samples must be positive")
    span = maximum - minimum
    step = math.tau / samples
    if math.tau - step < span < math.tau + step:
        return minimum + math.tau - step
    if 0 < span <= math.tau:
        return maximum
    raise ValueError(f"invalid horizontal lidar span: {span} rad")


def _write_lidar(element: ET.Element, sensor: Sensor) -> None:
    spec = sensor.spec
    lidar = ET.SubElement(element, "lidar")
    scan = ET.SubElement(lidar, "scan")
    horizontal = ET.SubElement(scan, "horizontal")
    samples = spec["samples"]
    minimum = spec["min_angle_rad"]
    maximum = horizontal_scan_max_angle(minimum, spec["max_angle_rad"], samples)
    ET.SubElement(horizontal, "samples").text = str(samples)
    ET.SubElement(horizontal, "resolution").text = "1"
    ET.SubElement(horizontal, "min_angle").text = str(minimum)
    ET.SubElement(horizontal, "max_angle").text = str(maximum)
    if sensor.type == "3d_lidar":
        vertical = ET.SubElement(scan, "vertical")
        ET.SubElement(vertical, "samples").text = str(spec["channels"])
        ET.SubElement(vertical, "min_angle").text = str(spec["vertical_min_angle_rad"])
        ET.SubElement(vertical, "max_angle").text = str(spec["vertical_max_angle_rad"])
    distance = ET.SubElement(lidar, "range")
    ET.SubElement(distance, "min").text = str(spec["range_min_m"])
    ET.SubElement(distance, "max").text = str(spec["range_max_m"])


def write_sensors(model: ET.Element, sensors: tuple[Sensor, ...], report: LossReport) -> None:
    links = {link.get("name"): link for link in model.findall("link")}
    for sensor in sensors:
        link = links.get(sensor.link)
        if link is None:
            raise ConvertError(
                f"sdformat did not preserve link {sensor.link!r} for sensor {sensor.name!r}"
            )
        kind = _SDF_TYPES[sensor.type]
        element = ET.SubElement(link, "sensor", name=sensor.name, type=kind)
        ET.SubElement(element, "update_rate").text = str(sensor.update_rate_hz)
        ET.SubElement(element, "always_on").text = "1"
        ET.SubElement(element, "topic").text = f"{model.attrib['name']}/{sensor.name}"
        if kind == "gpu_lidar":
            _write_lidar(element, sensor)
        elif kind in ("camera", "depth_camera"):
            camera = ET.SubElement(element, "camera")
            ET.SubElement(camera, "horizontal_fov").text = str(sensor.spec["horizontal_fov_rad"])
            image = ET.SubElement(camera, "image")
            ET.SubElement(image, "width").text = str(sensor.spec["width_px"])
            ET.SubElement(image, "height").text = str(sensor.spec["height_px"])
            clip = ET.SubElement(camera, "clip")
            ET.SubElement(clip, "near").text = str(sensor.spec["clip_near_m"])
            ET.SubElement(clip, "far").text = str(sensor.spec["clip_far_m"])
            if kind == "depth_camera":
                for field in ("depth_min_m", "depth_max_m"):
                    report.register(
                        kind="sensor", name=sensor.name, field=field, value=sensor.spec[field],
                        status="unsupported", reason="no-official-sdf-element",
                    )
