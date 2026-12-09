"""Compose an Isaac scene from existing model USDs and a simulator-neutral layout."""

import math
import os
from pathlib import Path
from tempfile import NamedTemporaryFile

from pxr import Gf, Sdf, Tf, Usd, UsdGeom, UsdLux, UsdPhysics, UsdUtils

from asset_converter.errors import ConvertError
from asset_converter.ir.scene import Scene


def _child_path(world, name):
    if not Sdf.Path.IsValidIdentifier(name):
        raise ConvertError(f"invalid USD prim name: {name!r}")
    if world.GetChild(name):
        raise ConvertError(f"scene prim already exists: {world.GetPath()}/{name}")
    return world.GetPath().AppendChild(name)


def _set_pose(xform, pose):
    xform.AddTranslateOp().Set(Gf.Vec3d(*pose.xyz))
    xform.AddRotateXYZOp().Set(Gf.Vec3f(*map(math.degrees, pose.rpy)))


def _add_model(world, name, model, directory):
    xform = UsdGeom.Xform.Define(world.GetStage(), _child_path(world, name))
    # Author the placement before composing any xformOpOrder on the model root.
    _set_pose(xform, model.pose)
    relative = os.path.relpath(model.model, directory)
    xform.GetPrim().GetReferences().AddReference(f"./{relative}")


def _add_light(world, light):
    schema = UsdLux.DistantLight if light.type == "directional" else UsdLux.SphereLight
    source = schema.Define(world.GetStage(), _child_path(world, light.name))
    prim = source.GetPrim()
    _set_pose(source, light.pose)
    UsdLux.LightAPI(prim).CreateColorAttr(Gf.Vec3f(*light.color_rgb))
    UsdLux.ShadowAPI.Apply(prim).CreateShadowEnableAttr(light.cast_shadows)
    if light.type == "spot":
        shaping = UsdLux.ShapingAPI.Apply(prim)
        shaping.CreateShapingConeAngleAttr(math.degrees(light.outer_angle_rad / 2))


def emit_scene(scene: Scene, output: str | Path, packages=None) -> Path:
    """Write scene.usda with references relative to its final directory."""
    directory = Path(output).resolve()
    directory.mkdir(parents=True, exist_ok=True)
    destination = directory / "scene.usda"
    # A sibling has the final reference anchor and can be published in one rename.
    with NamedTemporaryFile(dir=directory, suffix=".usda", delete=False) as temp:
        staged = Path(temp.name)
    try:
        stage = Usd.Stage.CreateNew(str(staged))
        UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
        UsdGeom.SetStageMetersPerUnit(stage, 1)
        world = UsdGeom.Xform.Define(stage, "/World").GetPrim()
        stage.SetDefaultPrim(world)

        physics = UsdPhysics.Scene.Define(stage, "/World/physicsScene")
        gravity = scene.physics.gravity
        magnitude = math.hypot(*gravity)
        direction = tuple(v / magnitude for v in gravity) if magnitude else (0, 0, -1)
        physics.CreateGravityDirectionAttr(Gf.Vec3f(*direction))
        physics.CreateGravityMagnitudeAttr(magnitude)

        _add_model(world, "robot", scene.robot, directory)
        for obj in scene.objects:
            _add_model(world, obj.name or Path(obj.model).stem, obj, directory)
        for light in scene.lights:
            _add_light(world, light)

        stage.GetRootLayer().Save()
        layers, _, unresolved = UsdUtils.ComputeAllDependencies(str(staged))
        if unresolved:
            raise ConvertError(f"unresolved scene dependencies: {', '.join(sorted(unresolved))}")
        if errors := stage.GetCompositionErrors():
            raise ConvertError(f"cannot compose scene: {errors[0]}")
        if any(Path(layer.realPath) == destination for layer in layers):
            raise ConvertError(f"output would overwrite a scene dependency: {destination}")
        staged.replace(destination)
    except Tf.ErrorException as exc:
        raise ConvertError(f"cannot write {destination}: {exc}") from exc
    finally:
        staged.unlink(missing_ok=True)
    return destination
