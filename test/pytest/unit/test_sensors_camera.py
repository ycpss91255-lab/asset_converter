import math

import pytest
from pxr import Gf, Sdf, Usd, UsdGeom

from asset_converter.sensors.camera import (
    CameraError,
    author_camera,
    camera_optics,
)


def _stage():
    stage = Usd.Stage.CreateInMemory()
    UsdGeom.Xform.Define(stage, "/robot")
    UsdGeom.Xform.Define(stage, "/robot/head")
    return stage


def _kw(**over):
    kw = dict(width_px=640, height_px=480, horizontal_fov_rad=1.2,
              clip_near_m=0.1, clip_far_m=50.0)
    kw.update(over)
    return kw


def test_standard_camera_prim_and_attrs():
    stage = _stage()
    prim = author_camera(stage, "/robot/head", "cam0", **_kw())
    assert prim.GetPath() == Sdf.Path("/robot/head/cam0")
    assert prim.GetTypeName() == "Camera"
    # No OmniSensorAPI or any custom schema: plain UsdGeom.Camera.
    assert prim.GetAppliedSchemas() == []
    cam = UsdGeom.Camera(prim)
    assert cam.GetProjectionAttr().Get() == "perspective"
    assert cam.GetClippingRangeAttr().Get() == Gf.Vec2f(0.1, 50.0)
    h = cam.GetHorizontalApertureAttr().Get()
    v = cam.GetVerticalApertureAttr().Get()
    f = cam.GetFocalLengthAttr().Get()
    assert h == pytest.approx(20.955)
    assert v == pytest.approx(20.955 * 480 / 640)
    assert f == pytest.approx(h / (2 * math.tan(1.2 / 2)), rel=1e-6)


def test_fov_roundtrip_and_square_pixels():
    f, h, v = camera_optics(1280, 720, math.pi / 2)
    # 90 deg horizontal FOV -> focal == half aperture.
    assert f == pytest.approx(h / 2)
    assert 2 * math.atan(h / (2 * f)) == pytest.approx(math.pi / 2)
    assert v / h == pytest.approx(720 / 1280)


def test_custom_aperture():
    f, h, _ = camera_optics(640, 480, 1.0, horizontal_aperture=36.0)
    assert h == 36.0
    assert f == pytest.approx(36.0 / (2 * math.tan(0.5)))


def test_pose_looks_along_link_plus_x_with_z_up():
    stage = _stage()
    prim = author_camera(stage, "/robot/head", "cam0", **_kw(),
                         translation=(1, 2, 3))
    xf = UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(0)
    assert xf.Transform(Gf.Vec3d(0, 0, 0)) == Gf.Vec3d(1, 2, 3)
    # USD camera looks along -Z with +Y up; mapped to link +X forward, +Z up.
    fwd = xf.TransformDir(Gf.Vec3d(0, 0, -1))
    up = xf.TransformDir(Gf.Vec3d(0, 1, 0))
    assert (fwd - Gf.Vec3d(1, 0, 0)).GetLength() < 1e-6
    assert (up - Gf.Vec3d(0, 0, 1)).GetLength() < 1e-6


def test_explicit_orientation_overrides_default():
    stage = _stage()
    prim = author_camera(stage, "/robot/head", "cam0", **_kw(),
                         orientation=(1, 0, 0, 0))
    xf = UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(0)
    fwd = xf.TransformDir(Gf.Vec3d(0, 0, -1))
    assert (fwd - Gf.Vec3d(0, 0, -1)).GetLength() < 1e-6


def test_no_render_product_or_depth_schema():
    stage = _stage()
    author_camera(stage, "/robot/head", "cam0", **_kw())
    for prim in stage.Traverse():
        assert prim.GetTypeName() not in ("RenderProduct", "RenderVar")
        assert "OmniSensorDepthSensorSingleViewAPI" not in prim.GetAppliedSchemas()
    assert not stage.GetPrimAtPath("/Render")


@pytest.mark.parametrize("bad", [
    dict(width_px=0), dict(height_px=-1), dict(width_px=640.0),
    dict(width_px=True),
    dict(horizontal_fov_rad=0), dict(horizontal_fov_rad=math.pi),
    dict(horizontal_fov_rad=float("nan")), dict(horizontal_fov_rad=-1.0),
    dict(clip_near_m=0), dict(clip_near_m=-0.1),
    dict(clip_far_m=0.1), dict(clip_far_m=0.05),
    dict(clip_far_m=float("inf")), dict(clip_near_m=float("nan")),
])
def test_invalid_params_rejected(bad):
    stage = _stage()
    with pytest.raises(CameraError):
        author_camera(stage, "/robot/head", "cam0", **_kw(**bad))
    assert not stage.GetPrimAtPath("/robot/head/cam0")


def test_missing_link_raises():
    with pytest.raises(CameraError, match="not found"):
        author_camera(_stage(), "/nope", "cam0", **_kw())


def test_existing_prim_raises():
    stage = _stage()
    author_camera(stage, "/robot/head", "cam0", **_kw())
    with pytest.raises(CameraError, match="already exists"):
        author_camera(stage, "/robot/head", "cam0", **_kw())


def test_invalid_name_raises():
    with pytest.raises(CameraError, match="valid prim name"):
        author_camera(_stage(), "/robot/head", "bad name", **_kw())
