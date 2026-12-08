import math

import pytest

from asset_converter.frontends.sensors import SensorsError, load_sensors
from asset_converter.ir.model import Sensor

_CAM = (
    'name = "c"\ntype = "camera"\nlink = "cam"\nupdate_rate_hz = 30\n'
    "width_px = 640\nheight_px = 480\nhorizontal_fov_rad = 1.0\n"
    "clip_near_m = 0.03\nclip_far_m = 100\n"
)
_DEPTH = (
    _CAM.replace('"camera"', '"depth_camera"').replace('"c"', '"d"')
    + "depth_min_m = 0.6\ndepth_max_m = 6.0\n"
)
_L2 = (
    'name = "l"\ntype = "2d_lidar"\nlink = "cam"\nupdate_rate_hz = 10\n'
    "samples = 360\nmin_angle_rad = -3.14\nmax_angle_rad = 3.14\n"
    "range_min_m = 0.1\nrange_max_m = 12\n"
)
_L3 = (
    _L2.replace('"2d_lidar"', '"3d_lidar"').replace('"l"', '"l3"')
    + "channels = 16\nvertical_min_angle_rad = -0.26\n"
    "vertical_max_angle_rad = 0.26\n"
)
_IMU = (
    'name = "i"\ntype = "imu"\nlink = "base"\nupdate_rate_hz = 200\n'
    '[sensor.extras]\nanything = "ok"\n'
)
_LINKS = {"base", "cam"}


def _doc(*bodies, head='schema_version = "1.0"\n'):
    return head + "".join("[[sensor]]\n" + b + "\n" for b in bodies)


def _load(tmp_path, text, links=_LINKS):
    p = tmp_path / "sensors.toml"
    p.write_text(text)
    return load_sensors(p, links)


def _sub(s, old, new):
    assert old in s, old
    return s.replace(old, new, 1)


def test_all_five_types_load(tmp_path):
    out = _load(tmp_path, _doc(_CAM, _DEPTH, _L2, _L3, _IMU))
    assert [s.type for s in out] == [
        "camera", "depth_camera", "2d_lidar", "3d_lidar", "imu"]
    assert all(isinstance(s, Sensor) for s in out)
    cam, depth, l2, l3, imu = out
    assert (cam.name, cam.link, cam.update_rate_hz) == ("c", "cam", 30.0)
    assert dict(cam.spec) == {
        "width_px": 640, "height_px": 480, "horizontal_fov_rad": 1.0,
        "clip_near_m": 0.03, "clip_far_m": 100.0,
    }
    assert isinstance(cam.spec["width_px"], int)
    assert dict(depth.spec)["depth_max_m"] == 6.0
    assert dict(l2.spec)["samples"] == 360
    assert dict(l3.spec)["channels"] == 16
    assert dict(imu.spec) == {}
    assert dict(imu.extras) == {"anything": "ok"}


@pytest.mark.parametrize("body", [
    _sub(_L2, 'name = "l"', 'name = "roof_scanner"'),
    _sub(_L3, 'name = "l3"', 'name = "roof_scanner"'),
], ids=["2d_lidar", "3d_lidar"])
def test_fractional_lidar_rate_rejected_at_load(tmp_path, body):
    body = _sub(body, "update_rate_hz = 10", "update_rate_hz = 7.5")
    with pytest.raises(SensorsError) as exc:
        _load(tmp_path, _doc(body))
    assert "roof_scanner" in str(exc.value)
    assert "7.5" in str(exc.value)


@pytest.mark.parametrize("body,rate", [
    (_CAM, 30), (_DEPTH, 30), (_IMU, 200),
], ids=["camera", "depth_camera", "imu"])
def test_non_lidar_fractional_rate_preserved(tmp_path, body, rate):
    body = _sub(body, f"update_rate_hz = {rate}", "update_rate_hz = 7.5")
    sensor, = _load(tmp_path, _doc(body))
    assert sensor.update_rate_hz == 7.5


def test_extras_not_checked_and_kept(tmp_path):
    s = _load(tmp_path, _doc(_CAM + "[sensor.extras]\nnoise = 0.007\nx = [1]\n"))[0]
    assert dict(s.extras) == {"noise": 0.007, "x": [1]}
    assert "noise" not in s.spec


def test_links_none_skips_link_existence_check(tmp_path):
    p = tmp_path / "sensors.toml"
    p.write_text(_doc(_sub(_CAM, '"cam"', '"ghost"')))
    assert load_sensors(p)[0].link == "ghost"


@pytest.mark.parametrize(
    "text, needle",
    [
        (_doc(_sub(_CAM, 'name = "c"\n', "")), "sensor[0].name"),
        (_doc(_sub(_CAM, "width_px = 640\n", "")), "sensor[0] 'c'.width_px: missing"),
        (_doc(_sub(_CAM, "update_rate_hz = 30\n", "")), "update_rate_hz: missing"),
        (_doc(_sub(_L3, "channels = 16\n", "")), "channels: missing"),
        (_doc(_sub(_DEPTH, "depth_max_m = 6.0\n", "")), "depth_max_m: missing"),
        (_doc(_sub(_CAM, "640", '"640"')), "width_px: must be a positive integer"),
        (_doc(_sub(_CAM, "640", "640.0")), "width_px: must be a positive integer"),
        (_doc(_sub(_CAM, "640", "-1")), "width_px: must be a positive integer"),
        (_doc(_sub(_CAM, "= 30\n", "= true\n")), "update_rate_hz: must be a finite"),
        (_doc(_sub(_CAM, "= 30\n", "= 0\n")), "update_rate_hz: must be > 0"),
        (_doc(_sub(_CAM, "1.0", "inf")), "horizontal_fov_rad: must be a finite"),
        (_doc(_sub(_CAM, "1.0", "nan")), "horizontal_fov_rad: must be a finite"),
        (_doc(_sub(_CAM, "1.0", "0")), "horizontal_fov_rad: must be in (0, pi)"),
        (_doc(_sub(_CAM, "1.0", "3.2")), "horizontal_fov_rad: must be in (0, pi)"),
        (_doc(_sub(_CAM, "0.03", "0")), "clip_near_m: must be > 0"),
        (_doc(_sub(_CAM, "0.03", "100")), "clip_near_m must be < clip_far_m"),
        (_doc(_sub(_DEPTH, "0.6", "-0.1")), "depth_min_m: must be >= 0"),
        (_doc(_sub(_DEPTH, "0.6", "6.0")), "depth_min_m must be < depth_max_m"),
        (_doc(_sub(_L2, "-3.14", "3.14")), "min_angle_rad must be < max_angle_rad"),
        (_doc(_sub(_L2, "-3.14", "-4")), "must be <= 2*pi"),
        (_doc(_sub(_L2, "samples = 360", "samples = 0")), "samples: must be a positive integer"),
        (_doc(_sub(_L2, "0.1", "-0.1")), "range_min_m: must be >= 0"),
        (_doc(_sub(_L2, "0.1", "12")), "range_min_m must be < range_max_m"),
        (_doc(_sub(_L3, "-0.26", "0.26")),
         "vertical_min_angle_rad must be < vertical_max_angle_rad"),
        (_doc(_sub(_L3, "-0.26", "-2")), "vertical_min_angle_rad: must be in [-pi/2, pi/2]"),
        (_doc(_sub(_CAM, '"camera"', '"lidar"')), "type: must be one of"),
        (_doc(_CAM + "color = 1\n"), "sensor[0] 'c'.color: unknown field"),
        (_doc(_IMU.replace("[sensor.extras]", "[sensor.isaac]")), "isaac: unknown field"),
        (_doc(_CAM + "depth_min_m = 1\n"), "depth_min_m: unknown field"),  # not a camera field
        (_doc(_sub(_IMU, "[sensor.extras]", "width_px = 3\n[sensor.extras]")),
         "width_px: unknown field"),
        (_doc(_CAM + "extras = 3"), "extras: must be a table"),
        (_doc(_CAM, _CAM), "duplicate name 'c'"),
        (_doc(_sub(_CAM, '"cam"', '"nope"')), "link: 'nope' is not a link of the URDF"),
        (_doc(_sub(_CAM, 'link = "cam"\n', "")), "link: must be a non-empty string"),
        (_doc(_CAM, head=""), "schema_version: missing"),
        (_doc(_CAM, head='schema_version = "2.0"\n'), "schema_version: major"),
        (_doc(_CAM, head='schema_version = 1\n'), "schema_version: must be a major.minor"),
        (_doc(_CAM) + "[gazebo]\nx = 1\n", "gazebo: unknown field"),
        ('schema_version = "1.0"\n', "no [[sensor]]"),
        ('schema_version = "1.0"\nsensor = 3\n', "sensor: must be an array of tables"),
    ],
)
def test_invalid_input_names_the_field(tmp_path, text, needle):
    with pytest.raises(SensorsError) as e:
        _load(tmp_path, text)
    assert needle in str(e.value)


def test_all_problems_listed_at_once(tmp_path):
    bad = _sub(_sub(_CAM, "640", '"x"'), "1.0", "inf") + "color = 1\n"
    text = _doc(bad, _sub(_IMU, '"base"', '"ghost"'), head='schema_version = "9.0"\n')
    with pytest.raises(SensorsError) as e:
        _load(tmp_path, text)
    msg = str(e.value)
    for needle in ("schema_version", "width_px", "horizontal_fov_rad",
                   "color: unknown field", "sensor[1] 'i'.link"):
        assert needle in msg
    assert "4 error" in msg or "5 error" in msg


def test_invalid_toml_and_missing_file(tmp_path):
    p = tmp_path / "sensors.toml"
    p.write_text("this is = = not toml")
    with pytest.raises(SensorsError, match="invalid TOML"):
        load_sensors(p)
    with pytest.raises(SensorsError, match="cannot read"):
        load_sensors(tmp_path / "missing.toml")


def test_two_pi_span_within_tolerance_accepted(tmp_path):
    t = _sub(_L2, "min_angle_rad = -3.14\nmax_angle_rad = 3.14\n",
             f"min_angle_rad = {-math.pi!r}\nmax_angle_rad = {math.pi!r}\n")
    assert _load(tmp_path, _doc(t))[0].spec["max_angle_rad"] == math.pi
