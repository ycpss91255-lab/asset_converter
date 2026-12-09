"""Gazebo conversion backend."""

import re
import shutil
import subprocess
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path

from asset_converter.collision_report import report_collision_losses
from asset_converter.contact import DEFAULT_FRICTION
from asset_converter.errors import ConvertError
from asset_converter.backends.gazebo.drive import write_drives
from asset_converter.backends.gazebo.mesh import bundle_meshes
from asset_converter.backends.gazebo.sensors import preserve_sensor_mounts, write_sensors
from asset_converter.ir.model import Sensor
from asset_converter.loss_report import LossReport
from asset_converter.world_link import WORLD_LINK_NAME, WorldLinkError, urdf_has_world_link


_ANSI = re.compile(r"\x1b\[[0-?]*[ -/]*[@-~]")
_DIAGNOSTIC = re.compile(r"\b(?:error|warning)\b|is not modeled in sdf", re.IGNORECASE)


def _gz_sdf(option: str, path: Path) -> bytes:
    try:
        result = subprocess.run(["gz", "sdf", option, path], capture_output=True)
    except FileNotFoundError as exc:
        raise ConvertError("Gazebo requires 'gz' on PATH (gz-harmonic or gz-ionic)") from exc
    except OSError as exc:
        raise ConvertError(f"cannot run gz sdf {option}: {exc}") from exc

    # Ionic can exit successfully after reporting a parser failure on stderr.
    stderr = _ANSI.sub("", result.stderr.decode("utf-8", errors="replace"))
    if result.stdout.lstrip().startswith(b"The 'gz' command provides a command line interface"):
        raise ConvertError("gz sdf is unavailable (on Ionic, install sdformat15-cli)")
    diagnostic = next((line.strip() for line in stderr.splitlines() if _DIAGNOSTIC.search(line)), "")
    if diagnostic or result.returncode:
        detail = diagnostic or " ".join(stderr.split()) or f"exit code {result.returncode}"
        raise ConvertError(f"gz sdf {option} failed: {detail}")
    return result.stdout


def _check_link_inertials(robot: ET.Element) -> None:
    try:
        urdf_has_world_link(robot)
    except WorldLinkError as exc:
        raise ConvertError(str(exc)) from exc
    link_names = {link.get("name") for link in robot.findall("link")}
    parent_by_child = {}
    children_by_parent = {}
    for joint in robot.findall("joint"):
        parent = joint.find("parent")
        child = joint.find("child")
        if parent is None or child is None:
            continue  # gz reports malformed joints.
        for endpoint in (parent, child):
            reference = endpoint.get("link")
            if reference is not None and reference not in link_names:
                raise ConvertError(
                    f"URDF joint {joint.get('name')!r} has unknown {endpoint.tag} link {reference!r}"
                )
        name = parent.get("link")
        parent_by_child[child.get("link")] = name
        children_by_parent.setdefault(name, []).append((joint.get("type"), child.get("link")))

    inertial_links = {link.get("name") for link in robot.findall("link[inertial]")}
    fixed_children = {
        name: {child for _, child in joints}
        for name, joints in children_by_parent.items()
        if all(kind == "fixed" for kind, _ in joints)
    }
    # A footprint can inherit inertia from a fixed child. The world anchor
    # can attach either to that footprint or directly to a massive link.
    base_frames = {name for name, children in fixed_children.items() if children & inertial_links}
    if fixed_children.get(WORLD_LINK_NAME, set()) & base_frames:
        base_frames.add(WORLD_LINK_NAME)

    for link in robot.findall("link"):
        if link.find("inertial") is not None:
            continue
        name = link.get("name")
        if (
            len(link) == 0
            and parent_by_child.get(name) in (None, WORLD_LINK_NAME)
            and name in base_frames
        ):
            continue
        raise ConvertError(f"URDF link {name!r} has no <inertial>")


def _read_sdf(source: Path) -> ET.Element:
    stdout = _gz_sdf("-p", source)
    try:
        root = ET.fromstring(stdout)
    except (ET.ParseError, ValueError, LookupError) as exc:
        raise ConvertError(f"gz sdf -p returned invalid XML: {exc}") from exc
    if root.tag != "sdf" or not root.get("version"):
        raise ConvertError("gz sdf -p must return a versioned <sdf> root")
    if len(root) != 1 or root[0].tag != "model" or root[0].find("link") is None:
        raise ConvertError("gz sdf -p must return a single model with at least one link")
    return root


def _reduced_friction(robot, sdf, source, overrides) -> dict[tuple[str, str], float]:
    """Index moved collisions by their final SDF (link name, collision name)."""
    surviving = {link.get("name") for link in sdf.findall("model/link")}
    reduced = [
        link for link in robot.findall("link")
        if link.get("name") not in surviving and link.find("collision") is not None
    ]
    if not reduced or not overrides:
        return {}

    # Keep collision names intact so sdformat produces the same final names.
    # Only the scratch parse sees these mesh URIs. Its private directory
    # gives them a namespace independent of the input model's assets.
    friction_by_uri = {}
    for index, link in enumerate(reduced):
        marker = (source.parent / f"friction-{index}.stl").as_uri()
        friction_by_uri[marker] = overrides.get(link.get("name"), DEFAULT_FRICTION)
        for geometry in link.findall("collision/geometry"):
            geometry.clear()
            ET.SubElement(geometry, "mesh", filename=marker)
    ET.ElementTree(robot).write(source, encoding="utf-8", xml_declaration=True)
    marked = _read_sdf(source)
    moved = {}
    for link in marked.findall("model/link"):
        for collision in link.findall("collision"):
            uri = collision.findtext("geometry/mesh/uri")
            if uri in friction_by_uri:
                moved[link.attrib["name"], collision.attrib["name"]] = friction_by_uri[uri]
    return moved


def _child(parent: ET.Element, tag: str) -> ET.Element:
    child = parent.find(tag)
    return ET.SubElement(parent, tag) if child is None else child


def _parse_urdf(
    urdf: Path, stage: Path, overrides: dict[str, float], sensors: tuple[Sensor, ...]
) -> ET.Element:
    with tempfile.TemporaryDirectory(dir=stage) as tmp:
        source = Path(tmp) / urdf.name
        shutil.copyfile(urdf, source)
        tree = ET.parse(source)
        robot = tree.getroot()
        _check_link_inertials(robot)
        if sensors:
            preserve_sensor_mounts(robot, sensors)
            tree.write(source, encoding="utf-8", xml_declaration=True)
        root = _read_sdf(source)
        moved = _reduced_friction(robot, root, source, overrides)

    for link in root.findall("model/link"):
        name = link.attrib["name"]
        friction = overrides.get(name, DEFAULT_FRICTION)
        for collision in link.findall("collision"):
            value = moved.get((name, collision.attrib["name"]), friction)
            surface = _child(collision, "surface")
            ode = _child(_child(surface, "friction"), "ode")
            for field in ("mu", "mu2"):
                _child(ode, field).text = str(value)
    return root


def write_model(inputs, stage, report: LossReport) -> Path:
    urdf, packages, contact = inputs.urdf, inputs.packages, inputs.contact
    sensors = inputs.sensors or ()
    root = _parse_urdf(urdf, stage, contact.friction, sensors)
    model = root.find("model")
    name = model.get("name", "")
    if not name or Path(name).name != name or name == "..":
        raise ConvertError(f"invalid Gazebo model directory name: {name!r}")
    write_sensors(model, sensors, report)
    write_drives(model, inputs.drives or {}, report)
    directory = stage / name
    directory.mkdir()
    bundle_meshes(root, urdf.parent, packages or {}, directory / "meshes")
    report_collision_losses(contact.collisions, report, urdf.parent, packages)
    product = directory / "model.sdf"
    ET.ElementTree(root).write(product, encoding="utf-8", xml_declaration=True)
    if b"Valid." not in _gz_sdf("-k", product).splitlines():
        raise ConvertError("gz sdf -k did not confirm that model.sdf is valid")

    config = ET.Element("model")
    ET.SubElement(config, "name").text = name
    ET.SubElement(config, "version").text = "1.0"
    ET.SubElement(config, "sdf", version=root.attrib["version"]).text = product.name
    ET.indent(config)
    ET.ElementTree(config).write(directory / "model.config", encoding="utf-8", xml_declaration=True)
    return product.relative_to(stage)
