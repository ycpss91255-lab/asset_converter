"""Convert the tilt tray using the same command a reader runs in the converter image."""

import math
import shlex
import shutil
import subprocess
import tomllib
from pathlib import Path

import pytest
from pxr import Usd, UsdGeom, UsdPhysics, UsdShade


def test_reference_robot_xacro_to_usd(tmp_path):
    suite = Path(__file__).resolve().parents[1]
    # Reproduce the checkout layout so the command runs verbatim with fresh output.
    fixtures = tmp_path / "test/pytest/fixtures"
    shutil.copytree(suite / "fixtures", fixtures)
    readme = (fixtures / "tilt_tray/README.md").read_text(encoding="utf-8")
    example = readme.split("```bash\n", 1)[1].split("\n```", 1)[0]
    command = shlex.split(example.replace("\\\n", " "))
    run = subprocess.run(command, cwd=tmp_path, capture_output=True, text=True)
    # The CLI only publishes the USD after xacro expansion and URDF preflight pass.
    assert run.returncode == 0, run.stderr
    usd = tmp_path / "out/tilt_tray/tilt_tray.usda"
    assert str(usd) in run.stdout.splitlines(), run.stdout
    stage = Usd.Stage.Open(str(usd))
    layers = {Path(layer.realPath) for layer in stage.GetUsedLayers()}
    for name in ("Contents.usda", "Geometry.usda", "Physics.usda"):
        assert usd.parent / "Payload" / name in layers
    root = stage.GetDefaultPrim()
    assert root.GetName() == "tilt_tray"
    prims = list(Usd.PrimRange(root, Usd.TraverseInstanceProxies()))
    assert sum(p.HasAPI(UsdPhysics.ArticulationRootAPI) for p in prims) == 1
    bodies = {p.GetName(): p for p in prims if p.HasAPI(UsdPhysics.RigidBodyAPI)}
    assert set(bodies) == {"base", "tray"}
    for name, mass in (("base", 2.0), ("tray", 0.5)):
        assert UsdPhysics.MassAPI(bodies[name]).GetMassAttr().Get() == pytest.approx(mass)

    tray = bodies["tray"]
    # The tray is nested under the base and has its own visual mesh.
    marker, = [
        p for p in prims if p.GetPath().HasPrefix(bodies["base"].GetPath())
        and not p.GetPath().HasPrefix(tray.GetPath())
        and p.IsA(UsdGeom.Mesh) and not p.HasAPI(UsdPhysics.CollisionAPI)
    ]
    material, _ = UsdShade.MaterialBindingAPI(marker).ComputeBoundMaterial()
    assert material, f"{marker.GetPath()} has no bound visual material"
    surface, _, _ = material.ComputeSurfaceSource()
    assert surface, f"{material.GetPath()} has no surface shader"
    diffuse, = surface.GetInput("diffuseColor").GetValueProducingAttributes()
    # The DAE authors sRGB (0.8, 0.1, 0.1). USD stores the linearized RGB.
    assert tuple(diffuse.Get()) == pytest.approx((0.603827, 0.010023, 0.010023), abs=1e-4)

    colliders = [p for p in prims if p.HasAPI(UsdPhysics.CollisionAPI)]
    for collider in colliders:
        purpose = UsdGeom.Imageable(collider).ComputePurpose()
        assert purpose == UsdGeom.Tokens.guide, collider.GetPath()
    channel, = [
        p for p in colliders if p.GetPath().HasPrefix(tray.GetPath()) and p.IsA(UsdGeom.Mesh)
    ]
    assert channel.HasAPI(UsdPhysics.MeshCollisionAPI)
    assert UsdPhysics.MeshCollisionAPI(channel).GetApproximationAttr().Get() == (
        UsdPhysics.Tokens.convexDecomposition
    )
    bounds = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.guide])
    size = bounds.ComputeWorldBound(channel).ComputeAlignedRange().GetSize()
    assert max(size) * UsdGeom.GetStageMetersPerUnit(stage) == pytest.approx(0.4)

    with (fixtures / "tilt_tray/actuation.toml").open("rb") as config:
        settings, = tomllib.load(config)["joint"]
    assert settings["mode"] == "position"
    joint, = [p for p in prims if p.HasAPI(UsdPhysics.DriveAPI, "angular")]
    assert joint.IsA(UsdPhysics.RevoluteJoint)
    assert joint.GetName() == settings["joint"]
    assert UsdPhysics.Joint(joint).GetBody1Rel().GetTargets() == [tray.GetPath()]
    drive = UsdPhysics.DriveAPI(joint, "angular")
    assert drive.GetTypeAttr().Get() == UsdPhysics.Tokens.force
    # Position mode uses both TOML gains, converted from per radian to per degree.
    assert drive.GetStiffnessAttr().Get() == pytest.approx(math.radians(settings["kp_Nm_rad"]))
    assert drive.GetDampingAttr().Get() == pytest.approx(math.radians(settings["kd_Nms_rad"]))
