"""Assemble a relocatable MJCF scene from the single-model converter's output."""

import math
import tempfile
from pathlib import Path

import mujoco
import numpy as np

from asset_converter.backends.mujoco.model import write_model
from asset_converter.backends.mujoco.publish import REPORT_FILENAME, publish_mjcf
from asset_converter.errors import ConvertError
from asset_converter.model_input import load_model, model_input
from asset_converter.ir.scene import Scene
from asset_converter.loss_report import LossReport


def _quaternion(rpy):
    quat = np.empty(4)
    # Uppercase axes are fixed in space: roll, then pitch, then yaw.
    mujoco.mju_euler2Quat(quat, rpy, "XYZ")
    return quat


def _add_light(world, light, report):
    kinds = {"directional": mujoco.mjtLightType.mjLIGHT_DIRECTIONAL,
             "spot": mujoco.mjtLightType.mjLIGHT_SPOT,
             "point": mujoco.mjtLightType.mjLIGHT_POINT}
    direction = np.empty(3)
    mujoco.mju_rotVecQuat(direction, (0, 0, -1), _quaternion(light.pose.rpy))
    lamp = world.add_light(name=light.name, type=kinds[light.type], pos=light.pose.xyz,
                           dir=direction, diffuse=light.color_rgb, castshadow=light.cast_shadows)
    if light.type == "spot":
        lamp.cutoff = math.degrees(light.outer_angle_rad / 2)
    elif light.type == "point":
        report.register(kind="light", name=light.name, field="type", value="point",
                        status="unsupported", reason="the default MuJoCo renderer does not "
                        "support point lights")


def _assemble(scene, packages, models, stage):
    spec = mujoco.MjSpec()
    spec.modelname = "scene"
    spec.option.gravity = scene.physics.gravity
    spec.option.timestep = scene.physics.step_s
    if scene.ground:
        spec.worldbody.add_geom(name="ground", type=mujoco.mjtGeom.mjGEOM_PLANE, size=(0, 0, 1))

    report = LossReport("mujoco")
    converted = {}
    instances = [("robot", scene.robot)]
    instances.extend((obj.name, obj) for obj in scene.objects)
    for name, instance in instances:
        if instance.model not in converted:
            with model_input(Path(instance.model), packages, None) as (urdf, roots):
                model = load_model("mujoco", urdf, roots)
                losses = LossReport("mujoco")
                xml = models / write_model(model, models, losses)
            converted[instance.model] = xml.read_text(encoding="utf-8"), losses
        model_xml, losses = converted[instance.model]
        # Each attachment needs its own spec, including repeated instances of one model.
        child = mujoco.MjSpec.from_string(model_xml)
        prefix = f"{name}/"
        frame = spec.worldbody.add_frame(pos=instance.pose.xyz, quat=_quaternion(instance.pose.rpy))
        spec.attach(child, frame=frame, prefix=prefix)
        report.include(losses, prefix=prefix)
    for light in scene.lights:
        _add_light(spec.worldbody, light, report)

    # Use the same relative mesh names for in-memory compilation and on disk.
    meshes = stage / "meshes"
    if (models / "meshes").exists():
        (models / "meshes").rename(meshes)
        # Instance prefixes belong to mesh names. Their files share the
        # content-addressed basenames produced by the model converter.
        for mesh in spec.meshes:
            mesh.file = Path(mesh.file).name
        spec.meshdir = "meshes"
        spec.assets = {f"meshes/{mesh.name}": mesh.read_bytes() for mesh in meshes.iterdir()}
    spec.compile()
    xml = stage / "scene.xml"
    xml.write_text(spec.to_xml(), encoding="utf-8")
    mujoco.MjSpec.from_file(str(xml)).compile()
    report.emit()
    report.write_json(stage / REPORT_FILENAME)


def emit_scene(scene: Scene, output: str | Path, packages=None) -> Path:
    out = Path(output).resolve()
    out.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=out.parent) as tmp:
        models = Path(tmp) / "models"
        models.mkdir()
        stage = Path(tmp) / "scene"
        stage.mkdir()
        try:
            _assemble(scene, packages, models, stage)
        except mujoco.FatalError as exc:
            raise ConvertError(f"cannot assemble MuJoCo scene: {exc}") from exc
        publish_mjcf(stage, out, Path("scene.xml"))
    return out / "scene.xml"
