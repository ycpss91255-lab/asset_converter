"""Read back the Isaac scene produced from existing model USDs."""

import math
from pathlib import Path

import pytest
from pxr import Sdf, Usd, UsdGeom, UsdLux, UsdPhysics, UsdUtils

from asset_converter import cli
from asset_converter.convert import ConvertError
from asset_converter.frontends.scene_toml import load_scene
from asset_converter.scene_isaac import emit_scene


_LAYOUT = Path(__file__).resolve().parents[1] / "fixtures" / "scene" / "layout.toml"


@pytest.fixture
def layout(tmp_path):
    mount = tmp_path / "sim_asset"
    for model, shape in (("robots/arm.usda", UsdGeom.Sphere), ("props/crate.usda", UsdGeom.Cube)):
        path = mount / model
        path.parent.mkdir(parents=True)
        stage = Usd.Stage.CreateNew(str(path))
        stage.SetDefaultPrim(UsdGeom.Xform.Define(stage, "/Model").GetPrim())
        shape.Define(stage, "/Model/geom")
        stage.GetRootLayer().Save()

    scene = tmp_path / "layout.toml"
    scene.write_text(_LAYOUT.read_text().replace(".urdf", ".usda") + """
[[light]]
name = "bulb"
type = "point"
pose = { xyz = [2, 3, 4], rpy = [0.1, -0.2, 0.3] }
color_rgb = [0.2, 0.4, 0.6]
cast_shadows = true
""")
    return scene, mount


def _emit(scene, out, *options):
    assert cli.main(["scene", str(scene), "--target", "isaac", "-o", str(out), *options]) == 0
    return Usd.Stage.Open(str(out / "scene.usda"))


def _assert_pose(prim, xyz, rpy):
    translate, rotate = UsdGeom.Xformable(prim).GetOrderedXformOps()
    assert translate.GetOpType() == UsdGeom.XformOp.TypeTranslate
    assert rotate.GetOpType() == UsdGeom.XformOp.TypeRotateXYZ
    assert tuple(translate.Get()) == pytest.approx(xyz)
    assert tuple(rotate.Get()) == pytest.approx(tuple(map(math.degrees, rpy)))


def test_scene_references_existing_models_with_independent_poses(layout, tmp_path, monkeypatch):
    scene, mount = layout
    monkeypatch.chdir(mount)  # Default mount for relative model paths.
    out = tmp_path / "published"
    stage = _emit(scene, out)
    for name, model, shape, xyz, rpy in [
        ("robot", "robots/arm.usda", UsdGeom.Sphere, (0, 0, 0.2), (0.3, 0.2, 0.1)),
        ("left_crate", "props/crate.usda", UsdGeom.Cube, (1, 2, 0.5), (0, 0, 1.57)),
        ("right_crate", "props/crate.usda", UsdGeom.Cube, (-1, 2, 0.5), (0, 0, -1.57)),
    ]:
        prim = stage.GetPrimAtPath(f"/World/{name}")
        assert prim.IsA(UsdGeom.Xform)
        reference, = prim.GetMetadata("references").GetAppliedItems()
        assert not Path(reference.assetPath).is_absolute()
        assert (out / reference.assetPath).resolve() == mount / model
        assert prim.GetChild("geom").IsA(shape)
        _assert_pose(prim, xyz, rpy)

    _, _, unresolved = UsdUtils.ComputeAllDependencies(str(out / "scene.usda"))
    assert not unresolved


def test_same_layout_produces_identical_scene_usda(layout, tmp_path):
    scene, mount = layout
    first, second = tmp_path / "first", tmp_path / "second"
    for out in (first, second):
        _emit(scene, out, "--package", f"sim_asset={mount}")
    assert (first / "scene.usda").read_bytes() == (second / "scene.usda").read_bytes()


def test_isaac_scene_output_matches_golden(layout, tmp_path, assert_golden_tree):
    scene, mount = layout
    out = tmp_path / "out"
    _emit(scene, out, "--package", f"sim_asset={mount}")
    assert_golden_tree("scene-isaac", out)


def test_scene_authors_si_gravity_and_uses_schema_attributes(layout, tmp_path):
    scene, mount = layout
    stage = _emit(scene, tmp_path / "out", "--package", f"sim_asset={mount}")
    physics, = [UsdPhysics.Scene(p) for p in stage.Traverse() if p.IsA(UsdPhysics.Scene)]
    gravity = (0.25, -0.5, -3.7)
    magnitude = math.hypot(*gravity)
    assert UsdGeom.GetStageMetersPerUnit(stage) == pytest.approx(1)
    assert UsdGeom.GetStageUpAxis(stage) == UsdGeom.Tokens.z
    assert physics.GetGravityMagnitudeAttr().Get() == pytest.approx(magnitude)
    assert tuple(physics.GetGravityDirectionAttr().Get()) == pytest.approx(
        tuple(component / magnitude for component in gravity)
    )
    for prim in stage.Traverse():
        for attr in prim.GetAuthoredAttributes():
            assert not attr.IsCustom(), attr.GetPath()


def test_scene_lights_preserve_pose_color_shadows_and_spot_half_angle(layout, tmp_path):
    scene, mount = layout
    stage = _emit(scene, tmp_path / "out", "--package", f"sim_asset={mount}")
    for name, schema, xyz, rpy, rgb, shadows in [
        ("sun", UsdLux.DistantLight, (0, 0, 5), (0, 0.4, 0), (1, 1, 1), True),
        ("lamp", UsdLux.SphereLight, (1, 0, 3), (0.2, 0.1, 0), (1, 0.9, 0.8), False),
        ("bulb", UsdLux.SphereLight, (2, 3, 4), (0.1, -0.2, 0.3), (0.2, 0.4, 0.6), True),
    ]:
        prim = stage.GetPrimAtPath(f"/World/{name}")
        assert prim.IsA(schema)
        _assert_pose(prim, xyz, rpy)
        assert tuple(UsdLux.LightAPI(prim).GetColorAttr().Get()) == pytest.approx(rgb)
        assert prim.HasAPI(UsdLux.ShadowAPI)
        enable = UsdLux.ShadowAPI(prim).GetShadowEnableAttr()
        assert enable.HasAuthoredValueOpinion()
        assert enable.Get() == shadows
    spot = stage.GetPrimAtPath("/World/lamp")
    assert spot.HasAPI(UsdLux.ShapingAPI)
    angle = UsdLux.ShapingAPI(spot).GetShapingConeAngleAttr()
    assert angle.Get() == pytest.approx(math.degrees(1.0 / 2))
    assert not stage.GetPrimAtPath("/World/bulb").HasAPI(UsdLux.ShapingAPI)


@pytest.mark.parametrize("missing", ["crate.usda", "geometry.usda"])
def test_isaac_emitter_reports_unresolved_model_dependencies(layout, tmp_path, missing):
    scene, mount = layout
    ir = load_scene(scene, packages={"sim_asset": mount})
    crate = Path(ir.objects[0].model)
    if missing == crate.name:
        crate.unlink()  # The model disappears after the loader validated it.
    else:
        layer = Sdf.Layer.FindOrOpen(str(crate))
        layer.subLayerPaths.append(missing)
        layer.Save()

    with pytest.raises(ConvertError, match="unresolved scene dependencies") as exc:
        emit_scene(ir, str(tmp_path / "out"))
    assert missing in str(exc.value)
