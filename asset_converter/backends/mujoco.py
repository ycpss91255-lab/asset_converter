"""Convert a preflighted URDF to relocatable MJCF with the official importer."""

from __future__ import annotations

import fcntl
import hashlib
import os
import tempfile
import xml.etree.ElementTree as ET
from contextlib import ExitStack
from pathlib import Path
from typing import Mapping

import mujoco

from asset_converter.backends.mujoco_sensors import check_sensors, write_optical_sensors
from asset_converter.collision_report import report_collision_losses
from asset_converter.contact import DEFAULT_FRICTION, ContactError, load_model_contact
from asset_converter.convert import ConvertError, check_joint_values, convert_model
from asset_converter.frontends.actuation import load_actuation
from asset_converter.frontends.sensors import load_sensors
from asset_converter.ir.model import Drive, Sensor
from asset_converter.ir.units import check_number
from asset_converter.loss_report import LossReport
from asset_converter.preflight import PreflightError, check_urdf, resolve_mesh_uri
from asset_converter.world_link import WORLD_LINK_NAME, urdf_has_world_link


_REPORT_FILENAME = "conversion_report.json"


def _conversion_report(robot: ET.Element, sensors: tuple[Sensor, ...]) -> LossReport:
    report = LossReport(target="mujoco")
    check_sensors(sensors, report)
    for joint in robot.findall("joint"):
        limit = joint.find("limit")
        if limit is not None and "velocity" in limit.attrib:
            report.register(kind="joint", name=joint.attrib["name"], field="velocity",
                            value=limit.attrib["velocity"], status="unsupported",
                            reason="MJCF has no native joint velocity limit")
    return report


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


def _check_moving_inertials(robot: ET.Element, anchored: bool) -> None:
    welded = set()
    if anchored:
        fixed_children = {}
        for joint in robot.findall("joint[@type='fixed']"):
            parent = joint.find("parent")
            child = joint.find("child")
            if parent is not None and child is not None:
                fixed_children.setdefault(parent.get("link"), []).append(child.get("link"))
        pending = [WORLD_LINK_NAME]
        while pending:
            name = pending.pop()
            if name not in welded:
                welded.add(name)
                pending.extend(fixed_children.get(name, ()))

    for link in robot.findall("link"):
        name = link.get("name")
        if name not in welded and link.find("inertial") is None:
            raise ConvertError(f"moving link '{name}' is missing <inertial>")


def _import_with_base_rule(robot: ET.Element, compiler: ET.Element) -> mujoco.MjSpec:
    anchored = urdf_has_world_link(robot)
    _check_moving_inertials(robot, anchored)
    # Use only URDF inertials, including on links welded to another body.
    compiler.attrib.update(balanceinertia="false", boundmass="0", boundinertia="0",
                           inertiafromgeom="false", settotalmass="-1")
    spec = mujoco.MjSpec.from_string(ET.tostring(robot, encoding="unicode"))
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
    model: ET.Element, robot: ET.Element, drives: Mapping[str, Drive],
) -> None:
    joints = {joint.get("name"): joint for joint in model.iterfind("./worldbody//joint")}
    for name, drive in drives.items():
        if name not in joints:
            raise ValueError(f"drive target {name!r} is missing from the imported model")
        if "armature_kgm2" in drive.extras:
            field = f"joint {name!r} extras.armature_kgm2"
            armature = check_number(drive.extras["armature_kgm2"], field)
            if armature < 0:
                raise ValueError(f"{field} must be non-negative")
            joints[name].set("armature", str(armature))

    # The URDF importer can discard equal bounds as if they were absent.
    for source in robot.findall("joint"):
        name = source.get("name")
        joint = joints.get(name)
        if joint is None:
            continue
        limit = source.find("limit")
        if source.get("type") == "continuous":
            joint.attrib.pop("range", None)
        elif source.get("type") in ("revolute", "prismatic") and limit is not None:
            lower, upper = limit.get("lower"), limit.get("upper")
            if lower is not None and upper is not None and float(lower) >= float(upper):
                raise ValueError(f"joint {name!r} needs lower < upper, got [{lower}, {upper}]")
        dynamics = source.find("dynamics")
        if dynamics is not None:
            for attr, mjcf_attr in (("damping", "damping"), ("friction", "frictionloss")):
                if attr in dynamics.attrib:
                    joint.set(mjcf_attr, dynamics.attrib[attr])

    for joint in model.iterfind("./worldbody//joint"):
        joint.set("limited", "true" if "range" in joint.attrib else "false")


def _actuator_elements(robot: ET.Element, drives: Mapping[str, Drive]) -> list[ET.Element]:
    limits = {
        joint.attrib["name"]: joint.find("limit[@effort]")
        for joint in robot.findall("joint[@name]")
    }
    elements = []
    for name, drive in drives.items():
        if drive.mode == "passive":
            continue
        limit = limits.get(name)
        raw_effort = limit.attrib["effort"] if limit is not None else None
        try:
            effort = float(raw_effort) if raw_effort is not None else None
            force_range = force_range_attrs(effort)
        except ValueError as e:
            raise ConvertError(
                f"joint {name!r} effort must be a non-negative number, got {raw_effort!r}"
            ) from e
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
    robot: ET.Element, stage: Path, filename: str, drives: Mapping[str, Drive],
    contact: Mapping[str, float], sensors: tuple[Sensor, ...],
) -> None:
    extension = robot.find("mujoco")
    if extension is None:
        extension = ET.SubElement(robot, "mujoco")
    compiler = extension.find("compiler")
    if compiler is None:
        compiler = ET.SubElement(extension, "compiler")
    compiler.attrib.update(angle="radian", discardvisual="false", fusestatic="false",
                           meshdir=str(stage / "meshes"))
    # Validate raw effort before the URDF importer can reject it without the joint name.
    actuator_elements = _actuator_elements(robot, drives)
    spec = _import_with_base_rule(robot, compiler)
    for sensor in sensors:
        if sensor.type == "imu":
            site = spec.body(sensor.link).add_site(name=sensor.name)
            for suffix, kind in (("accelerometer", mujoco.mjtSensor.mjSENS_ACCELEROMETER),
                                 ("gyro", mujoco.mjtSensor.mjSENS_GYRO)):
                spec.add_sensor(name=f"{sensor.name}_{suffix}", type=kind,
                                objtype=mujoco.mjtObj.mjOBJ_SITE, objname=site.name)
    model = _serialize_model(spec, actuator_elements, contact)
    write_optical_sensors(model, sensors)
    _apply_joint_properties(model, robot, drives)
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


def _publish(stage: Path, out: Path, filename: str) -> None:
    # Serialize publishers so a rollback cannot remove a concurrent writer's
    # assets. Lock the existing parent directory without leaving a lock file.
    with ExitStack() as cleanup:
        parent = os.open(out.parent, os.O_RDONLY | os.O_DIRECTORY)
        cleanup.callback(os.close, parent)
        fcntl.flock(parent, fcntl.LOCK_EX)
        if not out.exists():
            stage.replace(out)
            return
        # Install immutable meshes first. Readers of either generation of the
        # XML can open every referenced mesh across the final atomic replace.
        meshes = stage / "meshes"
        with ExitStack() as rollback:
            if meshes.exists():
                dest = out / "meshes"
                if dest.is_symlink():
                    raise ValueError(f"expected a mesh directory at {dest}")
                if not dest.exists():
                    dest.mkdir()
                    rollback.callback(dest.rmdir)
                for src in meshes.iterdir():
                    dst = dest / src.name
                    if dst.exists() or dst.is_symlink():
                        if dst.is_symlink() or dst.read_bytes() != src.read_bytes():
                            raise ValueError(f"conflicting mesh at {dst}")
                    else:
                        src.replace(dst)
                        rollback.callback(dst.unlink)
            # Keep the previous report available for rollback until the XML is installed.
            report = out / _REPORT_FILENAME
            backup = stage.parent / "previous-report"
            had_report = os.path.lexists(report)
            if had_report:
                os.link(report, backup, follow_symlinks=False)
            (stage / _REPORT_FILENAME).replace(report)
            if had_report:
                rollback.callback(backup.replace, report)
            else:
                rollback.callback(report.unlink)
            (stage / filename).replace(out / filename)
            rollback.pop_all()


def convert_urdf(
    urdf_path: str | Path,
    out_dir: str | Path,
    packages: Mapping[str, str | Path] | None = None,
    contact: str | Path | None = None,
    actuation: str | Path | None = None,
    sensors: str | Path | None = None,
    *,
    strict: bool = False,
    xacro_args: Mapping[str, str] | None = None,
) -> Path:
    return convert_model(
        "mujoco", urdf_path, out_dir, packages, contact, actuation, sensors,
        strict=strict, xacro_args=xacro_args,
    )


def stage_model(urdf, stage, packages, contact=None, actuation=None, sensors=None):
    """Convert one prepared URDF in a staging directory shared with its meshes."""
    robot = check_urdf(urdf, packages, target="mujoco")
    if robot.tag != "robot":
        raise ValueError(f"{urdf}: expected a URDF <robot> root")
    drives = load_actuation(actuation, urdf) if actuation is not None else {}
    check_joint_values(robot, drives)
    sensor_list = ()
    if sensors is not None:
        sensor_list = load_sensors(sensors, {link.get("name") for link in robot.findall("link")})

    settings = load_model_contact(contact, robot)
    report = _conversion_report(robot, sensor_list)
    report_collision_losses(settings.collisions, report, urdf.parent, packages)
    filename = urdf.stem + ".xml"
    _stage_meshes(robot, urdf.parent, packages or {}, stage / "meshes")
    try:
        _write_model(robot, stage, filename, drives, settings.friction, sensor_list)
    except ConvertError:
        raise
    except (mujoco.FatalError, ValueError) as e:
        raise ValueError(f"cannot convert {urdf}: {e}") from e
    return stage / filename, report


def convert_prepared_urdf(urdf, out, packages, contact, actuation, sensors, *, strict) -> Path:
    """Publish the MJCF and loss report, rejecting reported losses in strict mode."""
    filename = urdf.stem + ".xml"
    if urdf in (out / filename, out / _REPORT_FILENAME):
        raise ValueError(f"output would overwrite input URDF {urdf}")
    out.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=out.parent) as tmp:
        stage = Path(tmp) / "model"
        stage.mkdir()
        _, report = stage_model(urdf, stage, packages, contact, actuation, sensors)
        loss_count = report.emit()
        if strict and loss_count:
            raise ConvertError(f"strict conversion failed (reported losses: {loss_count})")
        report.write_json(stage / _REPORT_FILENAME)
        _publish(stage, out, filename)
    return out / filename
