import math

import pytest
from pxr import Sdf, Usd, UsdGeom

from asset_converter.convert import convert_urdf
from asset_converter.ir.model import Sensor
from asset_converter.frontends.sensors import SensorsError
from asset_converter.sensors.apply import apply_sensors
from asset_converter.sensors.depth_camera import is_depth_camera
from asset_converter.sensors.lidar import lidar_elevation_count

_INERTIAL = (
    '<inertial><mass value="1"/>'
    '<inertia ixx="1" ixy="0" ixz="0" iyy="1" iyz="0" izz="1"/></inertial>'
)
_BOX = '<geometry><box size="1 1 1"/></geometry>'
_URDF = f"""<?xml version="1.0"?>
<robot name="r">
  <link name="base_link">{_INERTIAL}
    <visual>{_BOX}</visual><collision>{_BOX}</collision></link>
  <link name="sensor-link">{_INERTIAL}<visual>{_BOX}</visual></link>
  <joint name="m" type="fixed"><parent link="base_link"/>
    <child link="sensor-link"/><origin xyz="1 0 0"/></joint>
</robot>"""

_CAM_SPEC = dict(width_px=640, height_px=480, horizontal_fov_rad=1.0,
                 clip_near_m=0.03, clip_far_m=100.0)
_L2_SPEC = dict(samples=360, min_angle_rad=-math.pi, max_angle_rad=math.pi,
                range_min_m=0.1, range_max_m=12.0)
_L3_SPEC = dict(_L2_SPEC, samples=1800, channels=16,
                vertical_min_angle_rad=math.radians(-15),
                vertical_max_angle_rad=math.radians(15))


def _all_sensors(link="base_link"):
    return (
        Sensor("cam", "camera", link, 30, spec=_CAM_SPEC),
        Sensor("depth", "depth_camera", link, 30,
               spec=dict(_CAM_SPEC, depth_min_m=0.6, depth_max_m=6.0)),
        Sensor("scan", "2d_lidar", link, 10, spec=_L2_SPEC),
        Sensor("velo", "3d_lidar", link, 10, spec=_L3_SPEC),
        Sensor("imu0", "imu", link, 200),
    )


@pytest.fixture
def usd(tmp_path):
    urdf = tmp_path / "r.urdf"
    urdf.write_text(_URDF)
    return convert_urdf(urdf, tmp_path / "out")


def _link(stage, name):
    return next(p for p in stage.Traverse()
                if p.GetName() == name and p.IsA(UsdGeom.Xform))


def _bytes(usd_path):
    return {p.name: p.read_bytes() for p in usd_path.parent.rglob("*.usda")}


def test_five_types_authored_under_their_link(usd):
    paths = apply_sensors(usd, _all_sensors())
    stage = Usd.Stage.Open(str(usd))
    base = _link(stage, "base_link").GetPath()
    assert paths == [str(base.AppendChild(n))
                     for n in ("cam", "depth", "scan", "velo", "imu0")]
    cam, depth, scan, velo, imu = (stage.GetPrimAtPath(p) for p in paths)
    assert cam.GetTypeName() == "Camera" and not is_depth_camera(cam)
    assert depth.GetTypeName() == "Camera" and is_depth_camera(depth)
    assert scan.GetTypeName() == "OmniLidar" and lidar_elevation_count(scan) == 1
    assert velo.GetTypeName() == "OmniLidar" and lidar_elevation_count(velo) == 16
    assert imu.GetTypeName() == "IsaacImuSensor"


def test_link_name_is_the_urdf_name_not_the_sanitized_prim_name(usd):
    apply_sensors(usd, [Sensor("i", "imu", "sensor-link", 100)])
    stage = Usd.Stage.Open(str(usd))
    prim = stage.GetPrimAtPath(
        next(p for p in stage.Traverse() if p.GetDisplayName() == "sensor-link"
             ).GetPath().AppendChild("i"))
    assert prim.GetTypeName() == "IsaacImuSensor"


def test_units_rad_to_deg_for_lidar(usd):
    paths = apply_sensors(usd, _all_sensors())
    stage = Usd.Stage.Open(str(usd))
    emitter = "omni:sensor:Core:emitterState:s001:"
    scan = stage.GetPrimAtPath(paths[2])
    assert list(scan.GetAttribute(emitter + "azimuthDeg").Get()) == [0.0]
    velo = stage.GetPrimAtPath(paths[3])
    elev = list(velo.GetAttribute(emitter + "elevationDeg").Get())
    assert elev[0] == pytest.approx(-15.0) and elev[-1] == pytest.approx(15.0)
    assert scan.GetAttribute("omni:sensor:Core:scanRateBaseHz").Get() == 10
    assert scan.GetAttribute("omni:sensor:Core:nearRangeM").Get() == pytest.approx(0.1)


@pytest.mark.parametrize("sensor_type,spec,update_rate_hz", [
    pytest.param("2d_lidar", _L2_SPEC, 5, id="2d-rotary-5Hz"),
    pytest.param("2d_lidar", dict(_L2_SPEC, samples=271, min_angle_rad=math.radians(-135),
                                  max_angle_rad=math.radians(135)), 15, id="2d-solid-state-15Hz"),
    pytest.param("3d_lidar", _L3_SPEC, 10, id="3d-10Hz"),
    pytest.param("3d_lidar", _L3_SPEC, 20, id="3d-20Hz"),
])
def test_lidar_tick_rate_matches_scan_rate(usd, sensor_type, spec, update_rate_hz):
    sensor = Sensor("scan", sensor_type, "base_link", update_rate_hz, spec=spec)
    path, = apply_sensors(usd, [sensor])
    stage = Usd.Stage.Open(str(usd))
    prim = stage.GetPrimAtPath(path)
    scan_rate = prim.GetAttribute("omni:sensor:Core:scanRateBaseHz").Get()
    tick_rate = prim.GetAttribute("omni:sensor:tickRate")
    assert scan_rate == update_rate_hz
    assert tick_rate.GetTypeName() == Sdf.ValueTypeNames.Float
    assert tick_rate.Get() == float(scan_rate)


def test_camera_values_come_from_the_spec(usd):
    paths = apply_sensors(usd, _all_sensors())
    stage = Usd.Stage.Open(str(usd))
    cam = stage.GetPrimAtPath(paths[0])
    focal = cam.GetAttribute("focalLength").Get()
    assert focal == pytest.approx(20.955 / (2 * math.tan(0.5)), rel=1e-6)
    assert tuple(cam.GetAttribute("clippingRange").Get()) == pytest.approx(
        (0.03, 100.0))


def test_sensor_specs_are_in_the_geometry_layer(usd):
    paths = apply_sensors(usd, _all_sensors())
    stage = Usd.Stage.Open(str(usd))
    for p in paths:
        stack = stage.GetPrimAtPath(p).GetPrimStack()
        assert {s.layer.GetDisplayName() for s in stack} == {"Geometry.usda"}
    # the layer that defines the link also holds the sensors; others untouched
    assert b"cam" in _bytes(usd)["Geometry.usda"]
    assert b"OmniLidar" not in _bytes(usd)["Physics.usda"]


def test_imu_on_a_link_without_rigid_body_fails_and_writes_nothing(tmp_path):
    path = tmp_path / "plain.usda"
    stage = Usd.Stage.CreateNew(str(path))
    root = UsdGeom.Xform.Define(stage, "/r")
    UsdGeom.Xform.Define(stage, "/r/base_link")
    stage.SetDefaultPrim(root.GetPrim())
    stage.Save()
    before = path.read_bytes()
    with pytest.raises(SensorsError, match=r"sensor 'i'.*RigidBodyAPI"):
        apply_sensors(path, [Sensor("i", "imu", "base_link", 100)])
    assert path.read_bytes() == before


def test_unknown_link_in_usd_lists_the_sensor(usd):
    before = _bytes(usd)
    with pytest.raises(SensorsError, match=r"sensor 'g'.*link 'ghost'"):
        apply_sensors(usd, [Sensor("g", "imu", "ghost", 10)])
    assert _bytes(usd) == before


def test_failure_in_a_later_sensor_leaves_files_untouched(usd):
    before = _bytes(usd)
    sensors = (
        Sensor("cam", "camera", "base_link", 30, spec=_CAM_SPEC),
        Sensor("bad name", "imu", "base_link", 100),
    )
    with pytest.raises(SensorsError, match="bad name"):
        apply_sensors(usd, sensors)
    assert _bytes(usd) == before


def test_partial_sweep_2d_lidar_is_saved_in_the_link_frame(usd):
    spec = dict(_L2_SPEC, samples=5, min_angle_rad=math.radians(-30),
                max_angle_rad=math.radians(90))
    path, = apply_sensors(usd, [Sensor("scan", "2d_lidar", "base_link", 20, spec=spec)])
    stage = Usd.Stage.Open(str(usd))
    scan = stage.GetPrimAtPath(path)
    assert scan.GetParent() == _link(stage, "base_link")
    core = "omni:sensor:Core:"
    assert scan.GetAttribute(core + "scanType").Get() == "SOLID_STATE"
    assert scan.GetAttribute(core + "scanRateBaseHz").Get() == 20
    assert scan.GetAttribute(core + "patternFiringRateHz").Get() == 20
    angles = scan.GetAttribute(core + "emitterState:s001:azimuthDeg").Get()
    assert list(angles) == pytest.approx([30, 0, -30, -60, -90])


def test_partial_sweep_3d_lidar_is_reported_with_the_sensor_name(usd):
    spec = dict(_L3_SPEC, min_angle_rad=-math.radians(135),
                max_angle_rad=math.radians(135))
    with pytest.raises(SensorsError, match=r"sensor 'scan'.*360.*270"):
        apply_sensors(usd, [Sensor("scan", "3d_lidar", "base_link", 10, spec=spec)])


@pytest.mark.parametrize("typ,extra", [
    ("2d_lidar", {}),
    ("3d_lidar", dict(channels=4, vertical_min_angle_rad=-0.2,
                      vertical_max_angle_rad=0.2)),
])
def test_pm_3_14_lidar_is_accepted_as_full_turn(usd, typ, extra):
    spec = dict(_L2_SPEC, min_angle_rad=-3.14, max_angle_rad=3.14, **extra)
    apply_sensors(usd, [Sensor("scan", typ, "base_link", 10, spec=spec)])


def test_applying_twice_is_an_error_not_a_silent_overwrite(usd):
    apply_sensors(usd, _all_sensors())
    with pytest.raises(SensorsError, match="already exists"):
        apply_sensors(usd, _all_sensors())
