import pytest
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics

from asset_converter.sensors.imu import ImuError, author_imu


def _stage(rigid_on="/robot/base"):
    stage = Usd.Stage.CreateInMemory()
    UsdGeom.Xform.Define(stage, "/robot")
    UsdGeom.Xform.Define(stage, "/robot/base")
    UsdGeom.Xform.Define(stage, "/robot/base/child")
    if rigid_on:
        UsdPhysics.RigidBodyAPI.Apply(stage.GetPrimAtPath(rigid_on))
    return stage


def test_type_and_attrs():
    stage = _stage()
    prim = author_imu(stage, "/robot/base", "imu0")
    assert prim.GetPath() == Sdf.Path("/robot/base/imu0")
    assert prim.GetTypeName() == "IsaacImuSensor"
    assert prim.GetAppliedSchemas() == []
    assert not prim.GetMetadata("apiSchemas")
    assert prim.GetAttribute("enabled").Get() is True
    for n in ("linearAccelerationFilterWidth", "angularVelocityFilterWidth",
              "orientationFilterWidth"):
        assert prim.GetAttribute(n).Get() == 1


def test_pose_applied():
    stage = _stage()
    prim = author_imu(stage, "/robot/base", "imu0",
                      translation=(1, 2, 3), orientation=(1, 0, 0, 0))
    # IsaacImuSensor is not a registered schema, so read the ops as attributes.
    assert prim.GetAttribute("xformOp:translate").Get() == Gf.Vec3d(1, 2, 3)
    assert prim.GetAttribute("xformOp:orient").Get() == Gf.Quatf(1, 0, 0, 0)
    assert prim.GetAttribute("xformOpOrder").Get() == ["xformOp:translate", "xformOp:orient"]


def test_ancestor_rigid_body_ok():
    stage = _stage("/robot/base")
    prim = author_imu(stage, "/robot/base/child", "imu0")
    assert prim.GetTypeName() == "IsaacImuSensor"


def test_no_rigid_body_raises():
    stage = _stage(rigid_on=None)
    with pytest.raises(ImuError, match="RigidBodyAPI"):
        author_imu(stage, "/robot/base", "imu0")
    assert not stage.GetPrimAtPath("/robot/base/imu0")


def test_missing_link_raises():
    with pytest.raises(ImuError, match="not found"):
        author_imu(_stage(), "/nope", "imu0")


def test_existing_prim_raises():
    stage = _stage()
    author_imu(stage, "/robot/base", "imu0")
    with pytest.raises(ImuError, match="exists"):
        author_imu(stage, "/robot/base", "imu0")


@pytest.mark.parametrize("bad", ["a/b", "1x", "", "a b", "a.b"])
def test_invalid_name_raises(bad):
    stage = _stage()
    with pytest.raises(ImuError, match="valid prim name"):
        author_imu(stage, "/robot/base", bad)


def test_invalid_name_checked_before_rigid_body_and_link():
    # name is the cheapest check, so it must win over the other errors
    with pytest.raises(ImuError, match="valid prim name"):
        author_imu(_stage(rigid_on=None), "/robot/base", "1x")
    with pytest.raises(ImuError, match="valid prim name"):
        author_imu(_stage(), "/nope", "a/b")


@pytest.mark.parametrize("bad", [(0, 0, 0, 0), (0.0, 0.0, 0.0, 0.0)])
def test_zero_quaternion_raises(bad):
    stage = _stage()
    with pytest.raises(ImuError, match="quaternion"):
        author_imu(stage, "/robot/base", "imu0", orientation=bad)
    assert not stage.GetPrimAtPath("/robot/base/imu0")


@pytest.mark.parametrize("bad", [(1, 0, 0), (1, 0, 0, 0, 0),
                                 (float("nan"), 0, 0, 0),
                                 (float("inf"), 0, 0, 0)])
def test_malformed_quaternion_raises(bad):
    with pytest.raises(ImuError, match="quaternion"):
        author_imu(_stage(), "/robot/base", "imu0", orientation=bad)


def test_non_unit_quaternion_is_normalized():
    stage = _stage()
    prim = author_imu(stage, "/robot/base", "imu0", orientation=(2, 0, 0, 0))
    assert prim.GetAttribute("xformOp:orient").Get() == Gf.Quatf(1, 0, 0, 0)
    prim = author_imu(stage, "/robot/base", "imu1", orientation=(1, 1, 1, 1))
    q = prim.GetAttribute("xformOp:orient").Get()
    assert q.GetReal() == pytest.approx(0.5)
    assert q.GetImaginary() == Gf.Vec3f(0.5, 0.5, 0.5)
