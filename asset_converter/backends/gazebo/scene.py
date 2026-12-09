"""Write and validate a Gazebo world from the scene IR."""

import subprocess
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path

from asset_converter.errors import ConvertError
from asset_converter.ir.model import Pose
from asset_converter.ir.scene import Scene, SceneLight


def _pose(parent: ET.Element, pose: Pose) -> None:
    ET.SubElement(parent, "pose").text = " ".join(map(str, (*pose.xyz, *pose.rpy)))


def _include(world: ET.Element, model: str, pose: Pose, name: str | None = None) -> None:
    include = ET.SubElement(world, "include")
    # The loader resolves the mount or package root. An absolute filename also
    # works when the Gazebo server starts in a different working directory.
    ET.SubElement(include, "uri").text = model
    if name is not None:
        ET.SubElement(include, "name").text = name
    _pose(include, pose)


def _light(world: ET.Element, light: SceneLight) -> None:
    element = ET.SubElement(world, "light", name=light.name, type=light.type)
    _pose(element, light.pose)
    ET.SubElement(element, "diffuse").text = " ".join(map(str, (*light.color_rgb, 1)))
    ET.SubElement(element, "cast_shadows").text = "true" if light.cast_shadows else "false"
    if light.type in ("directional", "spot"):
        ET.SubElement(element, "direction").text = "0 0 -1"
    if light.type == "spot":
        spot = ET.SubElement(element, "spot")
        ET.SubElement(spot, "inner_angle").text = "0"
        ET.SubElement(spot, "outer_angle").text = str(light.outer_angle_rad)
        ET.SubElement(spot, "falloff").text = "0"


def _ground(world: ET.Element) -> None:
    model = ET.SubElement(world, "model", name="ground_plane")
    ET.SubElement(model, "static").text = "true"
    link = ET.SubElement(model, "link", name="ground")
    for tag in ("collision", "visual"):
        surface = ET.SubElement(link, tag, name=tag)
        plane = ET.SubElement(ET.SubElement(surface, "geometry"), "plane")
        ET.SubElement(plane, "normal").text = "0 0 1"
        ET.SubElement(plane, "size").text = "100 100"


def emit_scene(scene: Scene, output: str | Path, packages=None) -> Path:
    sdf = ET.Element("sdf", version="1.10")
    world = ET.SubElement(sdf, "world", name="scene")
    ET.SubElement(world, "gravity").text = " ".join(map(str, scene.physics.gravity))
    physics = ET.SubElement(world, "physics", name="default_physics", type="ode")
    ET.SubElement(physics, "max_step_size").text = str(scene.physics.step_s)
    for library, system in (("physics", "Physics"), ("sensors", "Sensors"),
                            ("imu", "Imu"), ("scene-broadcaster", "SceneBroadcaster")):
        plugin = ET.SubElement(world, "plugin", filename=f"gz-sim-{library}-system",
                               name=f"gz::sim::systems::{system}")
        if system == "Sensors":
            ET.SubElement(plugin, "render_engine").text = "ogre2"
    _include(world, scene.robot.model, scene.robot.pose)
    for obj in scene.objects:
        _include(world, obj.model, obj.pose, obj.name)
    for light in scene.lights:
        _light(world, light)
    if scene.ground:
        _ground(world)

    destination = Path(output) / "scene.sdf"
    destination.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=destination.parent) as tmp:
        staged = Path(tmp) / destination.name
        ET.indent(sdf)
        ET.ElementTree(sdf).write(staged, encoding="utf-8", xml_declaration=True)
        # Gazebo's native bindings belong to the distro Python, outside the
        # converter's virtualenv. Keep its shared libraries in that process.
        validator = Path(__file__).resolve().parents[2] / "checks" / "scene_sdf.py"
        result = subprocess.run(["/usr/bin/python3", "-I", validator, staged],
                                capture_output=True, text=True)
        if result.returncode:
            detail = " ".join(result.stderr.split()) or f"exit code {result.returncode}"
            raise ConvertError(f"Gazebo scene validation failed: {detail}")
        staged.replace(destination)
    return destination
