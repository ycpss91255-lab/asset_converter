"""Convert a preflighted URDF to relocatable MJCF with the official importer."""

from __future__ import annotations

import hashlib
import xml.etree.ElementTree as ET
from copy import deepcopy
from pathlib import Path
from typing import Mapping

import mujoco

from asset_converter.backends.mujoco.sensors import check_sensors, write_optical_sensors
from asset_converter.collision_report import report_collision_losses
from asset_converter.contact import DEFAULT_FRICTION, ContactError
from asset_converter.errors import ConvertError
from asset_converter.ir.model import Robot, Sensor
from asset_converter.loss_report import LossReport
from asset_converter.preflight import PreflightError, resolve_mesh_uri
from asset_converter.validation import check_number
from asset_converter.world_link import WORLD_LINK_NAME, urdf_has_world_link


def _register_losses(robot: ET.Element, sensors: tuple[Sensor, ...], report: LossReport) -> None:
    check_sensors(sensors, report)
    for joint in robot.findall("joint"):
        limit = joint.find("limit")
        if limit is not None and "velocity" in limit.attrib:
            report.register(kind="joint", name=joint.attrib["name"], field="velocity",
                            value=limit.attrib["velocity"], status="unsupported",
                            reason="MJCF has no native joint velocity limit")


def _stage_meshes(
    robot: ET.Element, urdf_dir: Path, packages: Mapping[str, str | Path], meshdir: Path,
) -> None:
    # The URDF importer strips directories. Content-based filenames also let
    # multiple models in the same output directory share immutable assets.
    names = {}
    for mesh in robot.iter("mesh"):
        path, problem = resolve_mesh_uri(mesh.attrib["filename"], urdf_dir, packages)
        if problem:
            raise PreflightError([problem])
        if path not in names:
            data = path.read_bytes()
            name = hashlib.sha256(data).hexdigest() + path.suffix.lower()
            meshdir.mkdir(exist_ok=True)
            (meshdir / name).write_bytes(data)
            names[path] = name
        mesh.set("filename", names[path])


def _check_moving_inertials(robot: Robot, anchored: bool) -> None:
    welded = set()
    if anchored:
        fixed_children = {}
        for joint in robot.joints:
            if joint.type == "fixed":
                fixed_children.setdefault(joint.parent, []).append(joint.child)
        pending = [WORLD_LINK_NAME]
        while pending:
            name = pending.pop()
            if name not in welded:
                welded.add(name)
                pending.extend(fixed_children.get(name, ()))

    for link in robot.links:
        name = link.name
        if name not in welded and link.inertial is None:
            raise ConvertError(f"moving link '{name}' is missing <inertial>")


def _import_with_base_rule(
    robot: Robot, source_xml: ET.Element, compiler: ET.Element,
) -> mujoco.MjSpec:
    anchored = urdf_has_world_link(robot)
    _check_moving_inertials(robot, anchored)
    # Use only URDF inertials, including on links welded to another body.
    compiler.attrib.update(balanceinertia="false", boundmass="0", boundinertia="0",
                           inertiafromgeom="false", settotalmass="-1")
    spec = mujoco.MjSpec.from_string(ET.tostring(source_xml, encoding="unicode"))
    if not anchored:
        roots = spec.worldbody.bodies
        if len(roots) != 1:
            raise ValueError("expected a single URDF root link for the floating base")
        roots[0].add_freejoint()
    return spec


def _apply_friction(spec: mujoco.MjSpec, overrides: Mapping[str, float]) -> None:
    unused = set(overrides)
    # MJCF geom friction order and defaults: sliding, torsional, rolling.
    # https://mujoco.readthedocs.io/en/stable/XMLreference.html#body-geom-friction
    for body in spec.bodies:
        sliding = overrides.get(body.name, DEFAULT_FRICTION)
        for geom in body.geoms:
            # The URDF importer sets both contact masks to zero on visual geoms.
            if geom.contype or geom.conaffinity:
                geom.friction = (sliding, 0.005, 0.0001)
                unused.discard(body.name)
    if unused:
        raise ContactError(f"no imported collision for link(s): {', '.join(sorted(unused))}")


def force_range_attrs(effort: float | None) -> dict[str, str]:
    """Return MJCF actuator force limits for a URDF joint's effort."""
    if effort is None or effort == 0:
        return {"forcelimited": "false"}
    if effort > 0:
        return {"forcelimited": "true", "forcerange": f"{-effort} {effort}"}
    raise ValueError(f"effort must be non-negative, got {effort}")


def _apply_joint_properties(
    model: ET.Element, robot: Robot, source_xml: ET.Element,
) -> None:
    joints = {joint.get("name"): joint for joint in model.iterfind("./worldbody//joint")}
    for name, drive in robot.drives.items():
        if name not in joints:
            raise ValueError(f"drive target {name!r} is missing from the imported model")
        if "armature_kgm2" in drive.extras:
            field = f"joint {name!r} extras.armature_kgm2"
            armature = check_number(drive.extras["armature_kgm2"], field)
            if armature < 0:
                raise ValueError(f"{field} must be non-negative")
            joints[name].set("armature", str(armature))

    # The URDF importer can discard equal bounds as if they were absent.
    for source, element in zip(robot.joints, source_xml.findall("joint"), strict=True):
        name = source.name
        joint = joints.get(name)
        if joint is None:
            continue
        limit = source.limit
        if source.type == "continuous":
            joint.attrib.pop("range", None)
        elif source.type in ("revolute", "prismatic") and limit is not None:
            if limit.lower is not None and limit.lower == limit.upper:
                bounds = element.find("limit").attrib
                raise ValueError(f"joint {name!r} needs lower < upper, got "
                                 f"[{bounds['lower']}, {bounds['upper']}]")
        # These fields are copied verbatim to MJCF, including numeric spelling.
        dynamics = element.find("dynamics")
        if dynamics is not None:
            for attr, mjcf_attr in (("damping", "damping"), ("friction", "frictionloss")):
                if attr in dynamics.attrib:
                    joint.set(mjcf_attr, dynamics.attrib[attr])

    for joint in model.iterfind("./worldbody//joint"):
        joint.set("limited", "true" if "range" in joint.attrib else "false")


def _actuator_elements(robot: Robot) -> list[ET.Element]:
    limits = {joint.name: joint.limit for joint in robot.joints}
    elements = []
    for name, drive in robot.drives.items():
        if drive.mode == "passive":
            continue
        limit = limits[name]
        force_range = force_range_attrs(limit.effort if limit is not None else None)
        if drive.mode == "effort":
            # With unit gear the motor control and joint effort have the same units.
            actuator = ET.Element("motor", gear="1", ctrllimited=force_range["forcelimited"])
            if "forcerange" in force_range:
                actuator.set("ctrlrange", force_range["forcerange"])
        elif drive.mode == "position":
            actuator = ET.Element("position", kp=str(drive.kp_Nm_rad), kv=str(drive.kd_Nms_rad))
        else:
            actuator = ET.Element("velocity", kv=str(drive.kv_Nms_rad))
        actuator.attrib.update(name=name, joint=name, **force_range)
        elements.append(actuator)
    return elements


def _serialize_model(
    spec: mujoco.MjSpec, actuator_elements: list[ET.Element], contact: Mapping[str, float],
) -> ET.Element:
    _apply_friction(spec, contact)
    model = ET.fromstring(spec.to_xml())
    # to_xml() rounds to six significant digits. Use the imported SI bounds
    # so loading the published MJCF recovers the original joint range.
    ranges = {joint.name: joint.range for joint in spec.joints if any(joint.range)}
    for joint in model.iterfind("./worldbody//joint"):
        bounds = ranges.get(joint.get("name"))
        if bounds is not None:
            joint.set("range", " ".join(str(float(value)) for value in bounds))

    # to_xml() elides default values. Write the full spec vector even for
    # unnamed geoms, which retain their order within each imported body.
    for body in model.findall("worldbody") + model.findall("worldbody//body"):
        spec_body = spec.body(body.get("name", "world"))
        for geom, element in zip(spec_body.geoms, body.findall("geom"), strict=True):
            if geom.contype or geom.conaffinity:
                element.set("friction", " ".join(map(str, geom.friction)))

    if actuator_elements:
        actuators = model.find("actuator")
        if actuators is None:
            actuators = ET.SubElement(model, "actuator")
        actuators.extend(actuator_elements)
    return model


def _write_model(
    robot: Robot, source_xml: ET.Element, stage: Path, filename: str, contact: Mapping[str, float],
) -> None:
    extension = source_xml.find("mujoco")
    if extension is None:
        extension = ET.SubElement(source_xml, "mujoco")
    compiler = extension.find("compiler")
    if compiler is None:
        compiler = ET.SubElement(extension, "compiler")
    compiler.attrib.update(angle="radian", discardvisual="false", fusestatic="false",
                           meshdir=str(stage / "meshes"))
    actuator_elements = _actuator_elements(robot)
    spec = _import_with_base_rule(robot, source_xml, compiler)
    for sensor in robot.sensors:
        if sensor.type == "imu":
            site = spec.body(sensor.link).add_site(name=sensor.name)
            for suffix, kind in (("accelerometer", mujoco.mjtSensor.mjSENS_ACCELEROMETER),
                                 ("gyro", mujoco.mjtSensor.mjSENS_GYRO)):
                spec.add_sensor(name=f"{sensor.name}_{suffix}", type=kind,
                                objtype=mujoco.mjtObj.mjOBJ_SITE, objname=site.name)
    model = _serialize_model(spec, actuator_elements, contact)
    write_optical_sensors(model, robot.sensors)
    _apply_joint_properties(model, robot, source_xml)
    # The MJCF writer rounds to six significant digits. Keep the imported
    # mass at full precision so reloading preserves the total URDF mass.
    for body in model.iterfind("./worldbody//body"):
        inertial = body.find("inertial")
        if inertial is not None:
            inertial.set("mass", str(spec.body(body.attrib["name"]).mass))
    # from_string has no source directory. Once serialized, the same assets
    # resolve relative to the MJCF, including after moving the output tree.
    model_compiler = model.find("compiler")
    if model_compiler is None:
        model_compiler = ET.SubElement(model, "compiler")
    model_compiler.attrib.update(angle="radian", meshdir="meshes", inertiafromgeom="false")
    xml = stage / filename
    ET.ElementTree(model).write(xml, encoding="utf-8")
    mujoco.MjModel.from_xml_path(str(xml))


def write_model(model, stage, report):
    urdf, robot = model.urdf, model.robot
    source_xml = deepcopy(model.source_xml)
    # The loss report retains the original spelling of the velocity limit.
    _register_losses(source_xml, robot.sensors, report)
    report_collision_losses(model.contact.collisions, report, urdf.parent, model.packages)
    filename = urdf.stem + ".xml"
    _stage_meshes(source_xml, urdf.parent, model.packages or {}, stage / "meshes")
    try:
        _write_model(robot, source_xml, stage, filename, model.contact.friction)
    except ConvertError:
        raise
    except (mujoco.FatalError, ValueError) as e:
        raise ValueError(f"cannot convert {urdf}: {e}") from e
    return Path(filename)
