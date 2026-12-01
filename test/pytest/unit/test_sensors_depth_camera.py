import pytest
from pxr import Gf, Sdf, Usd, UsdGeom, UsdRender

from asset_converter.sensors.depth_camera import (
    DEPTH_API,
    DepthCameraError,
    author_depth_camera,
    is_depth_camera,
    validate_depth_camera,
)


def _stage():
    stage = Usd.Stage.CreateInMemory()
    UsdGeom.Xform.Define(stage, "/robot")
    UsdGeom.Xform.Define(stage, "/robot/head")
    return stage


def _kw(**over):
    kw = dict(width_px=640, height_px=480, horizontal_fov_rad=1.2,
              clip_near_m=0.1, clip_far_m=20.0)
    kw.update(over)
    return kw


def _api_items(prim):
    op = prim.GetMetadata("apiSchemas")
    return list(op.GetAddedOrExplicitItems()) if op else []


def _author(stage=None, **over):
    stage = stage or _stage()
    cam = author_depth_camera(stage, "/robot/head", "depth0", **_kw(**over))
    return stage, cam


def _product(stage):
    return [p for p in stage.Traverse() if p.GetTypeName() == "RenderProduct"]


def test_camera_is_standard_camera_and_product_has_api():
    stage, cam = _author()
    assert cam.GetTypeName() == "Camera"
    assert cam.GetPath() == Sdf.Path("/robot/head/depth0")
    assert UsdGeom.Camera(cam).GetClippingRangeAttr().Get() == Gf.Vec2f(0.1, 20.0)
    (prod,) = _product(stage)
    assert _api_items(prod) == [DEPTH_API]
    assert DEPTH_API == "OmniSensorDepthSensorSingleViewAPI"
    assert not prod.GetPath().HasPrefix(Sdf.Path("/Render"))


def test_camera_relationship_is_exactly_one_target():
    stage, cam = _author()
    (prod,) = _product(stage)
    assert prod.GetRelationship("camera").GetTargets() == [cam.GetPath()]


def test_resolution_from_params():
    stage, _ = _author(width_px=1280, height_px=720)
    (prod,) = _product(stage)
    assert UsdRender.Product(prod).GetResolutionAttr().Get() == Gf.Vec2i(1280, 720)


def test_ordered_vars_point_to_existing_vars_with_source_name():
    stage, _ = _author()
    (prod,) = _product(stage)
    targets = prod.GetRelationship("orderedVars").GetTargets()
    assert targets
    names = []
    for t in targets:
        var = stage.GetPrimAtPath(t)
        assert var and var.GetTypeName() == "RenderVar"
        sn = var.GetAttribute("sourceName").Get()
        assert sn == var.GetName()
        names.append(sn)
    assert "DistanceToImagePlaneSD" in names


def test_checker_true_for_depth_false_for_plain_camera():
    stage, cam = _author()
    plain = UsdGeom.Camera.Define(stage, "/robot/head/rgb").GetPrim()
    assert is_depth_camera(cam) is True
    assert is_depth_camera(plain) is False
    validate_depth_camera(cam)


def test_missing_ordered_vars_fails_validation():
    stage, cam = _author()
    (prod,) = _product(stage)
    prod.GetRelationship("orderedVars").ClearTargets(True)
    with pytest.raises(DepthCameraError, match="orderedVars"):
        validate_depth_camera(cam)


def test_ordered_var_pointing_to_missing_prim_fails():
    stage, cam = _author()
    (prod,) = _product(stage)
    prod.GetRelationship("orderedVars").SetTargets([Sdf.Path("/nope")])
    with pytest.raises(DepthCameraError, match="RenderVar"):
        validate_depth_camera(cam)


def test_source_name_mismatch_fails():
    stage, cam = _author()
    (prod,) = _product(stage)
    var = stage.GetPrimAtPath(prod.GetRelationship("orderedVars").GetTargets()[0])
    var.GetAttribute("sourceName").Set("Other")
    with pytest.raises(DepthCameraError, match="sourceName"):
        validate_depth_camera(cam)


def test_validate_rejects_plain_camera():
    stage = _stage()
    plain = UsdGeom.Camera.Define(stage, "/robot/head/rgb").GetPrim()
    with pytest.raises(DepthCameraError, match="no depth RenderProduct"):
        validate_depth_camera(plain)


def test_two_camera_targets_is_not_depth_camera():
    stage, cam = _author()
    (prod,) = _product(stage)
    other = UsdGeom.Camera.Define(stage, "/robot/head/other").GetPrim()
    prod.GetRelationship("camera").SetTargets([cam.GetPath(), other.GetPath()])
    assert is_depth_camera(cam) is False


def test_render_product_under_render_scope_is_ignored_by_checker():
    stage, cam = _author()
    (prod,) = _product(stage)
    UsdGeom.Scope.Define(stage, "/Render")
    # Move the whole product (and its vars) under /Render.
    editor = Usd.NamespaceEditor(stage)
    new = Sdf.Path("/Render/p")
    assert editor.MovePrimAtPath(prod.GetPath(), new)
    assert editor.ApplyEdits()
    assert is_depth_camera(cam) is False


def test_author_rejects_render_product_under_render():
    stage = _stage()
    UsdGeom.Scope.Define(stage, "/Render")  # parent exists: only the guard rejects
    with pytest.raises(DepthCameraError, match="/Render"):
        author_depth_camera(stage, "/robot/head", "d", **_kw(),
                            render_product_path="/Render/d_product")
    assert not stage.GetPrimAtPath("/Render/d_product")
    assert not stage.GetPrimAtPath("/robot/head/d")


def test_invalid_params_author_nothing():
    stage = _stage()
    with pytest.raises(Exception):
        author_depth_camera(stage, "/robot/head", "d", **_kw(width_px=0))
    assert not stage.GetPrimAtPath("/robot/head/d")
    assert _product(stage) == []


def test_existing_product_path_rejected_without_leaving_camera():
    stage = _stage()
    UsdGeom.Scope.Define(stage, "/robot/head/d_RenderProduct")
    with pytest.raises(DepthCameraError, match="exists"):
        author_depth_camera(stage, "/robot/head", "d", **_kw())
    assert not stage.GetPrimAtPath("/robot/head/d")
