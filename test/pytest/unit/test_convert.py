import textwrap

import pytest
from pxr import Usd, UsdGeom, UsdPhysics

from asset_converter.convert import ConvertError, convert_urdf
from asset_converter.drive import drive_axis
from asset_converter.preflight import PreflightError
from asset_converter.world_link import find_synthetic_root_joint

_OBJ = textwrap.dedent("""\
    v 0 0 0
    v 1 0 0
    v 1 1 0
    v 0 1 0
    f 1 2 3 4
    """)

_INERTIAL = (
    '<inertial><mass value="1"/>'
    '<inertia ixx="1" ixy="0" ixz="0" iyy="1" iyz="0" izz="1"/></inertial>'
)


def _mesh_link(name, uri):
    return f"""
      <link name="{name}">
        {_INERTIAL}
        <visual><geometry><mesh filename="{uri}"/></geometry></visual>
        <collision><geometry><mesh filename="{uri}"/></geometry></collision>
      </link>"""


def _urdf(body):
    return f'<?xml version="1.0"?><robot name="r">{body}</robot>'


def _make_package(tmp_path):
    """A package outside the URDF's directory tree (auto-search can't find it)."""
    pkg = tmp_path / "pkgs" / "mycam_description"
    (pkg / "meshes").mkdir(parents=True)
    (pkg / "meshes" / "cube.obj").write_text(_OBJ)
    src = tmp_path / "src"
    src.mkdir()
    return pkg, src


def _meshes(usd_path):
    stage = Usd.Stage.Open(str(usd_path))
    return [p for p in stage.Traverse() if p.IsA(UsdGeom.Mesh)]


def _pkg_urdf(extra=""):
    return _urdf(
        _mesh_link("base_link", "package://mycam_description/meshes/cube.obj")
        + extra
    )


def test_package_mesh_resolves_with_map(tmp_path):
    pkg, src = _make_package(tmp_path)
    urdf = src / "r.urdf"
    urdf.write_text(_pkg_urdf())
    out = convert_urdf(urdf, tmp_path / "out", {"mycam_description": pkg})
    assert out.is_absolute() and out.suffix == ".usda" and out.exists()
    assert len(_meshes(out)) == 2  # visual + collision


def test_relative_package_path_is_relative_to_urdf_dir(tmp_path):
    pkg, src = _make_package(tmp_path)
    urdf = src / "r.urdf"
    urdf.write_text(_pkg_urdf())
    out = convert_urdf(
        urdf, tmp_path / "out", {"mycam_description": "../pkgs/mycam_description"}
    )
    assert len(_meshes(out)) == 2


def test_missing_map_raises_instead_of_silent_degradation(tmp_path):
    _, src = _make_package(tmp_path)
    urdf = src / "r.urdf"
    urdf.write_text(_pkg_urdf())
    with pytest.raises(PreflightError, match="not in package map") as e:
        convert_urdf(urdf, tmp_path / "out")
    assert not isinstance(e.value, ConvertError)


def test_partial_degradation_is_detected(tmp_path):
    pkg, src = _make_package(tmp_path)
    urdf = src / "r.urdf"
    bad = _mesh_link("other", "package://nopkg/meshes/x.obj")
    joint = (
        '<joint name="j" type="fixed"><parent link="base_link"/>'
        '<child link="other"/></joint>'
    )
    urdf.write_text(_pkg_urdf(bad + joint))
    with pytest.raises(PreflightError, match="nopkg") as e:
        convert_urdf(urdf, tmp_path / "out", {"mycam_description": pkg})
    assert not isinstance(e.value, ConvertError)


def test_missing_mesh_file_raises_preflight_error(tmp_path):
    pkg, src = _make_package(tmp_path)
    urdf = src / "r.urdf"
    urdf.write_text(
        _urdf(_mesh_link("base_link", "package://mycam_description/meshes/nope.obj"))
    )
    with pytest.raises(PreflightError, match="mesh file not found") as e:
        convert_urdf(urdf, tmp_path / "out", {"mycam_description": pkg})
    assert not isinstance(e.value, ConvertError)
    assert not (tmp_path / "out").exists()  # failed before conversion


def test_urdf_without_meshes_converts(tmp_path):
    urdf = tmp_path / "r.urdf"
    urdf.write_text(_urdf(f'<link name="base_link">{_INERTIAL}</link>'))
    out = convert_urdf(urdf, tmp_path / "out")
    assert out.exists()


def test_world_rule_applied(tmp_path):
    pkg, src = _make_package(tmp_path)
    urdf = src / "r.urdf"
    urdf.write_text(_pkg_urdf())  # no world link -> floating base
    out = convert_urdf(urdf, tmp_path / "out", {"mycam_description": pkg})
    assert find_synthetic_root_joint(Usd.Stage.Open(str(out))) is None

    urdf_w = src / "w.urdf"
    urdf_w.write_text(
        _urdf(
            '<link name="world"/>'
            + _mesh_link("base_link", "package://mycam_description/meshes/cube.obj")
            + '<joint name="wj" type="fixed"><parent link="world"/>'
            '<child link="base_link"/></joint>'
        )
    )
    out_w = convert_urdf(urdf_w, tmp_path / "out_w", {"mycam_description": pkg})
    stage_w = Usd.Stage.Open(str(out_w))
    assert any(p.GetName() == "wj" for p in stage_w.Traverse())


def test_drives_applied(tmp_path):
    urdf = tmp_path / "r.urdf"
    urdf.write_text(
        _urdf(
            f'<link name="base_link">{_INERTIAL}</link>'
            f'<link name="arm">{_INERTIAL}</link>'
            '<joint name="rj" type="revolute"><parent link="base_link"/>'
            '<child link="arm"/><axis xyz="0 0 1"/>'
            '<limit lower="-1" upper="1" effort="10" velocity="1"/>'
            '<dynamics damping="0.5"/></joint>'
        )
    )
    out = convert_urdf(urdf, tmp_path / "out")
    stage = Usd.Stage.Open(str(out))
    joints = [p for p in stage.Traverse() if drive_axis(p) is not None]
    assert len(joints) == 1
    assert "PhysicsDriveAPI:angular" in joints[0].GetAppliedSchemas()
    drive = UsdPhysics.DriveAPI(joints[0], "angular")
    assert drive.GetMaxForceAttr().Get() == pytest.approx(10)


def _output_layers(out):
    """Every USD file the converter wrote (root, payload and sublayers)."""
    files = sorted(
        p for p in out.rglob("*")
        if p.suffix in {".usd", ".usda", ".usdc"}
    )
    assert len(files) > 1, "expected root plus payload/sub layers"
    return files


def test_every_output_layer_authors_z_up_and_meter_units(tmp_path):
    """Issue #44: upAxis=Z / metersPerUnit=1 explicitly authored (not defaults)."""
    pkg, src = _make_package(tmp_path)
    urdf = src / "r.urdf"
    urdf.write_text(_pkg_urdf())
    out = convert_urdf(urdf, tmp_path / "out", {"mycam_description": pkg})
    for path in _output_layers(tmp_path / "out"):
        stage = Usd.Stage.Open(str(path))
        keys = stage.GetRootLayer().pseudoRoot.ListInfoKeys()
        assert "upAxis" in keys and "metersPerUnit" in keys, path
        assert UsdGeom.GetStageUpAxis(stage) == UsdGeom.Tokens.z, path
        assert UsdGeom.GetStageMetersPerUnit(stage) == 1, path
    assert out in _output_layers(tmp_path / "out")


def _sensors_urdf(tmp_path):
    box = '<geometry><box size="1 1 1"/></geometry>'
    urdf = tmp_path / "s.urdf"
    urdf.write_text(_urdf(
        f'<link name="base_link">{_INERTIAL}<visual>{box}</visual>'
        f"<collision>{box}</collision></link>"
        f'<link name="top">{_INERTIAL}<visual>{box}</visual></link>'
        '<joint name="j" type="fixed"><parent link="base_link"/>'
        '<child link="top"/></joint>'
    ))
    return urdf


_SENSORS_TOML = """\
schema_version = "1.0"

[[sensor]]
name = "cam"
type = "camera"
link = "top"
update_rate_hz = 30
width_px = 640
height_px = 480
horizontal_fov_rad = 1.0
clip_near_m = 0.03
clip_far_m = 100

[[sensor]]
name = "depth"
type = "depth_camera"
link = "top"
update_rate_hz = 30
width_px = 640
height_px = 480
horizontal_fov_rad = 1.0
clip_near_m = 0.03
clip_far_m = 100
depth_min_m = 0.6
depth_max_m = 6.0

[[sensor]]
name = "scan"
type = "2d_lidar"
link = "base_link"
update_rate_hz = 10.0
samples = 360
min_angle_rad = -3.141592653589793
max_angle_rad = 3.141592653589793
range_min_m = 0.1
range_max_m = 12

[[sensor]]
name = "velo"
type = "3d_lidar"
link = "base_link"
update_rate_hz = 10.0
samples = 1800
min_angle_rad = -3.141592653589793
max_angle_rad = 3.141592653589793
range_min_m = 0.1
range_max_m = 30
channels = 16
vertical_min_angle_rad = -0.2617993877991494
vertical_max_angle_rad = 0.2617993877991494

[[sensor]]
name = "imu0"
type = "imu"
link = "base_link"
update_rate_hz = 200
[sensor.extras]
noise = 0.1
"""


def _sensors_file(tmp_path, text=_SENSORS_TOML):
    p = tmp_path / "sensors.toml"
    p.write_text(text)
    return p


def test_sensors_toml_is_authored_with_the_five_types(tmp_path):
    from asset_converter.sensors.depth_camera import is_depth_camera
    from asset_converter.sensors.lidar import lidar_elevation_count

    out = convert_urdf(_sensors_urdf(tmp_path), tmp_path / "out",
                       sensors=_sensors_file(tmp_path))
    stage = Usd.Stage.Open(str(out))
    by_name = {p.GetName(): p for p in stage.Traverse()
               if p.GetName() in ("cam", "depth", "scan", "velo", "imu0")}
    assert set(by_name) == {"cam", "depth", "scan", "velo", "imu0"}
    assert by_name["cam"].GetParent().GetName() == "top"
    assert by_name["scan"].GetParent().GetName() == "base_link"
    assert not is_depth_camera(by_name["cam"])
    assert is_depth_camera(by_name["depth"])
    assert lidar_elevation_count(by_name["scan"]) == 1
    assert lidar_elevation_count(by_name["velo"]) == 16
    for lidar in (by_name["scan"], by_name["velo"]):
        assert lidar.GetAttribute("omni:sensor:tickRate").Get() == 10
        assert lidar.GetAttribute("omni:sensor:Core:scanRateBaseHz").Get() == 10
    assert by_name["imu0"].GetTypeName() == "IsaacImuSensor"


def test_without_sensors_nothing_is_added(tmp_path):
    out = convert_urdf(_sensors_urdf(tmp_path), tmp_path / "out")
    stage = Usd.Stage.Open(str(out))
    assert not [p for p in stage.Traverse() if p.GetTypeName() == "Camera"]


def test_same_input_gives_byte_identical_output(tmp_path):
    urdf, toml = _sensors_urdf(tmp_path), _sensors_file(tmp_path)
    a = convert_urdf(urdf, tmp_path / "a", sensors=toml)
    b = convert_urdf(urdf, tmp_path / "b", sensors=toml)
    files_a = sorted(p.relative_to(a.parent) for p in a.parent.rglob("*") if p.is_file())
    files_b = sorted(p.relative_to(b.parent) for p in b.parent.rglob("*") if p.is_file())
    assert files_a == files_b and len(files_a) >= 4
    for rel in files_a:
        assert (a.parent / rel).read_bytes() == (b.parent / rel).read_bytes(), rel


def test_bad_sensors_toml_fails_before_any_output(tmp_path):
    from asset_converter.frontends.sensors import SensorsError

    toml = _sensors_file(
        tmp_path, _SENSORS_TOML.replace('link = "top"', 'link = "ghost"', 1)
        .replace("width_px = 640", 'width_px = "x"', 1))
    with pytest.raises(SensorsError) as e:
        convert_urdf(_sensors_urdf(tmp_path), tmp_path / "out", sensors=toml)
    assert "'ghost' is not a link of the URDF" in str(e.value)
    assert "width_px" in str(e.value)
    assert not (tmp_path / "out").exists()


def test_imu_on_the_world_link_without_rigid_body_is_an_error(tmp_path):
    from asset_converter.frontends.sensors import SensorsError

    urdf = tmp_path / "w.urdf"
    urdf.write_text(_urdf(
        '<link name="world"/>'
        f'<link name="b">{_INERTIAL}</link>'
        '<joint name="j" type="fixed"><parent link="world"/>'
        '<child link="b"/></joint>'
    ))
    toml = _sensors_file(tmp_path, _SENSORS_TOML.split("[[sensor]]")[0]
                         + '[[sensor]]\nname = "i"\ntype = "imu"\n'
                         'link = "world"\nupdate_rate_hz = 100\n')
    with pytest.raises(SensorsError, match=r"sensor 'i'.*RigidBodyAPI"):
        convert_urdf(urdf, tmp_path / "out", sensors=toml)


def _failing_imu_case(tmp_path):
    """URDF + sensors.toml that only fail after the converter has written."""
    urdf = tmp_path / "w.urdf"
    urdf.write_text(_urdf(
        '<link name="world"/>'
        f'<link name="b">{_INERTIAL}</link>'
        '<joint name="j" type="fixed"><parent link="world"/>'
        '<child link="b"/></joint>'
    ))
    toml = _sensors_file(tmp_path, _SENSORS_TOML.split("[[sensor]]")[0]
                         + '[[sensor]]\nname = "i"\ntype = "imu"\n'
                         'link = "world"\nupdate_rate_hz = 100\n')
    return urdf, toml


def _snapshot(root):
    return sorted((str(p.relative_to(root)), p.read_bytes() if p.is_file() else None)
                  for p in root.rglob("*"))


def test_post_step_failure_leaves_no_output(tmp_path):
    from asset_converter.frontends.sensors import SensorsError

    urdf, toml = _failing_imu_case(tmp_path)
    before = _snapshot(tmp_path)
    with pytest.raises(SensorsError, match="RigidBodyAPI"):
        convert_urdf(urdf, tmp_path / "out", sensors=toml)
    assert not (tmp_path / "out").exists()
    assert _snapshot(tmp_path) == before  # no staging leftovers either


def test_post_step_failure_keeps_existing_output_untouched(tmp_path):
    from asset_converter.frontends.sensors import SensorsError

    urdf, toml = _failing_imu_case(tmp_path)
    out = tmp_path / "out"
    (out / "Payload").mkdir(parents=True)
    (out / "mine.txt").write_text("keep")
    (out / "Payload" / "Contents.usda").write_text("old")
    before = _snapshot(tmp_path)
    with pytest.raises(SensorsError):
        convert_urdf(urdf, out, sensors=toml)
    assert _snapshot(tmp_path) == before


def test_any_post_step_failure_leaves_no_output(tmp_path, monkeypatch):
    from asset_converter.backends.isaac import model as isaac

    def boom(*a, **k):
        raise RuntimeError("late failure")

    monkeypatch.setattr(isaac, "apply_drives", boom)
    urdf = tmp_path / "r.urdf"
    urdf.write_text(_urdf(f'<link name="b">{_INERTIAL}</link>'))
    with pytest.raises(RuntimeError, match="late failure"):
        convert_urdf(urdf, tmp_path / "out")
    assert not (tmp_path / "out").exists()


def test_success_into_existing_output_dir_keeps_other_files(tmp_path):
    out = tmp_path / "out"
    out.mkdir()
    (out / "mine.txt").write_text("keep")
    urdf = tmp_path / "r.urdf"
    urdf.write_text(_urdf(f'<link name="b">{_INERTIAL}</link>'))
    usd = convert_urdf(urdf, out)
    assert usd.exists() and usd.parent == out
    assert (out / "mine.txt").read_text() == "keep"
    assert Usd.Stage.Open(str(usd)).GetDefaultPrim()


def test_actuation_drives_reach_the_staged_conversion(tmp_path):
    import math

    urdf = tmp_path / "r.urdf"
    urdf.write_text(_urdf(
        f'<link name="a">{_INERTIAL}</link><link name="b">{_INERTIAL}</link>'
        '<joint name="j" type="revolute"><parent link="a"/><child link="b"/>'
        '<limit lower="-1" upper="1" effort="1" velocity="1"/></joint>'))
    act = tmp_path / "act.toml"
    act.write_text('schema_version = "1.0"\n[[joint]]\njoint = "j"\nmode = "position"\n'
                   'kp_Nm_rad = 100\nkd_Nms_rad = 4\n')
    usd = convert_urdf(urdf, tmp_path / "out", actuation=act)
    stage = Usd.Stage.Open(str(usd))
    joint = next(p for p in stage.Traverse()
                 if p.IsA(UsdPhysics.Joint) and p.GetName() == "j")
    drive = UsdPhysics.DriveAPI(joint, "angular")
    assert drive.GetStiffnessAttr().Get() == pytest.approx(100.0 * math.pi / 180)
    assert drive.GetDampingAttr().Get() == pytest.approx(4.0 * math.pi / 180)


def test_new_output_dir_gets_the_umask_default_mode(tmp_path):
    import os

    umask = os.umask(0)
    os.umask(umask)
    urdf = tmp_path / "r.urdf"
    urdf.write_text(_urdf(f'<link name="b">{_INERTIAL}</link>'))
    out = tmp_path / "out"
    convert_urdf(urdf, out)
    assert (out.stat().st_mode & 0o777) == (0o777 & ~umask)


def test_unexpanded_xacro_fails_before_output(tmp_path):
    urdf = tmp_path / "r.urdf"
    urdf.write_text('<robot name="r"><link name="${namespace}base"/></robot>')
    with pytest.raises(PreflightError, match=r"\$\{namespace\}base") as e:
        convert_urdf(urdf, tmp_path / "out")
    assert not isinstance(e.value, ConvertError)
    assert not (tmp_path / "out").exists()
