import json
import math
import xml.etree.ElementTree as ET

import mujoco
import pytest

from asset_converter.backends.mujoco import convert_urdf
from asset_converter.backends.mujoco.sensors import write_optical_sensors
from asset_converter.convert import ConvertError
from asset_converter.frontends.sensors import load_sensors


@pytest.fixture
def sensor_rig(tmp_path):
    # Link -Y points along world +X. The near face of the wall is 3 m that way.
    path = tmp_path / "rig.urdf"
    path.write_text(f"""<robot name="rig">
      <link name="world"/>
      <link name="mount"/>
      <joint name="mount_joint" type="fixed">
        <parent link="world"/><child link="mount"/>
        <origin xyz="1 2 0.5" rpy="0 0 {math.pi / 2}"/>
      </joint>
      <link name="wall">
        <collision><geometry><box size="0.2 0.5 1"/></geometry></collision>
      </link>
      <joint name="wall_joint" type="fixed">
        <parent link="world"/><child link="wall"/><origin xyz="4.1 2 0.5"/>
      </joint>
    </robot>""")
    return path


def _sensor_config(tmp_path, kind, **fields):
    path = tmp_path / "sensors.toml"
    path.write_text(
        f'schema_version = "1.0"\n[[sensor]]\nname = "front"\ntype = "{kind}"\n'
        'link = "mount"\nupdate_rate_hz = 12\n'
        + "".join(f"{key} = {value}\n" for key, value in fields.items())
    )
    return path


@pytest.mark.parametrize("kind", ["camera", "depth_camera"])
def test_mujoco_camera_mount_and_optics(sensor_rig, tmp_path, load_mjcf, kind):
    depth = {"depth_min_m": 0.6, "depth_max_m": 8.5} if kind == "depth_camera" else {}
    sensors = _sensor_config(tmp_path, kind, width_px=800, height_px=450,
                             horizontal_fov_rad=1.2, clip_near_m=0.03, clip_far_m=20, **depth)
    path = convert_urdf(sensor_rig, tmp_path / "out", sensors=sensors)
    model = load_mjcf(path)
    assert model.ncam == 1
    cam = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_CAMERA, "front")
    assert cam >= 0
    assert model.cam_bodyid[cam] == model.body("mount").id
    assert model.cam_pos[cam] == pytest.approx([0, 0, 0])
    assert tuple(model.cam_resolution[cam]) == (800, 450)
    fovy = math.degrees(2 * math.atan(math.tan(1.2 / 2) * 450 / 800))
    assert model.cam_fovy[cam] == pytest.approx(fovy)

    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    axes = data.cam_xmat[cam].reshape(3, 3)
    assert data.cam_xpos[cam] == pytest.approx([1, 2, 0.5])
    assert -axes[:, 2] == pytest.approx([0, 1, 0], abs=1e-5)
    assert axes[:, 1] == pytest.approx([0, 0, 1], abs=1e-5)

    xml = ET.parse(path)
    assert xml.find(".//camera[@name='front']") is not None
    assert xml.find("visual/map") is None
    omitted = {"znear", "zfar", "clip_near_m", "clip_far_m", "depth_min_m", "depth_max_m",
               "update_rate_hz", "update_rate"}
    assert not any(omitted.intersection(el.attrib) or el.tag in omitted for el in xml.iter())
    assert {p.name for p in path.parent.iterdir() if p.is_file()} == {
        path.name, "conversion_report.json",
    }


def _lidar_config(tmp_path, samples=12, minimum=-3.14, maximum=3.14):
    return _sensor_config(tmp_path, "2d_lidar", samples=samples, min_angle_rad=minimum,
                          max_angle_rad=maximum, range_min_m=0.2, range_max_m=7.5)


@pytest.mark.parametrize(("minimum", "hit_index"), [
    pytest.param(-math.pi / 2, 0, id="wall-at-min-angle"),
    pytest.param(-math.pi, 3, id="wall-three-steps-after-min-angle"),
])
def test_mujoco_lidar_scan_reads_wall_and_misses(sensor_rig, tmp_path, load_mjcf, minimum, hit_index):
    samples = 12
    sensors = _lidar_config(tmp_path, samples, minimum, minimum + math.tau)
    path = convert_urdf(sensor_rig, tmp_path / "out", sensors=sensors)
    xml = ET.parse(path)
    replicate, = xml.findall(".//body[@name='mount']//replicate")
    assert int(replicate.attrib["count"]) == samples
    assert replicate.find(".//site") is not None
    rays = xml.findall("./sensor/rangefinder")
    assert len({ray.attrib["site"] for ray in rays}) == len(rays) == samples

    model = load_mjcf(path)
    data = mujoco.MjData(model)
    mujoco.mj_step(model, data)
    assert model.nsensor == samples
    for i in range(samples):
        assert model.sensor_type[i] == mujoco.mjtSensor.mjSENS_RANGEFINDER
        assert model.sensor_cutoff[i] == pytest.approx(7.5)
        site = model.sensor_objid[i]
        assert model.site_bodyid[site] == model.body("mount").id
        assert model.site_pos[site] == pytest.approx([0, 0, 0])
        distance = data.sensordata[model.sensor_adr[i]]
        if i == hit_index:
            assert abs(distance - 3) < 0.01
        else:
            assert distance == -1
        azimuth = minimum + math.tau * i / samples
        direction = data.site_xmat[site].reshape(3, 3)[:, 2]
        assert direction == pytest.approx([-math.sin(azimuth), math.cos(azimuth), 0], abs=1e-5)


def test_mujoco_lidar_rejects_missing_imported_link(tmp_path):
    sensors = load_sensors(_lidar_config(tmp_path))
    model = ET.fromstring("<mujoco><worldbody/></mujoco>")
    with pytest.raises(ConvertError, match="missing imported link 'mount' for sensor 'front'"):
        write_optical_sensors(model, sensors)


def test_mujoco_lidar_avoids_imu_site_name_collision(sensor_rig, tmp_path, load_mjcf):
    sensors = _lidar_config(tmp_path, samples=4)
    with sensors.open("a") as config:
        config.write("""
[[sensor]]
name = "front_0"
type = "imu"
link = "mount"
update_rate_hz = 100
""")
    model = load_mjcf(convert_urdf(sensor_rig, tmp_path / "out", sensors=sensors))
    imu_site = model.site("front_0").id
    for suffix in ("accelerometer", "gyro"):
        assert model.sensor_objid[model.sensor(f"front_0_{suffix}").id] == imu_site
    for i in range(4):
        name = f"front__{i}"
        ray = model.sensor(name).id
        assert model.sensor_type[ray] == mujoco.mjtSensor.mjSENS_RANGEFINDER
        assert model.sensor_objid[ray] == model.site(name).id


def test_mujoco_lidar_report_records_minimum_rate_and_no_hit(sensor_rig, tmp_path, capsys):
    path = convert_urdf(sensor_rig, tmp_path / "out", sensors=_lidar_config(tmp_path))
    report = json.loads((path.parent / "conversion_report.json").read_text())
    stderr = capsys.readouterr().err
    entries = [e for e in report["entries"] if (e["kind"], e["name"]) == ("sensor", "front")]
    for field, expected in [("range_min_m", 0.2), ("update_rate_hz", 12)]:
        entry, = (e for e in entries if e["field"] == field)
        assert entry["status"] == "unsupported"
        assert float(entry["value"]) == expected
        assert entry["reason"].strip()
        assert f"field=sensor/front.{field} value=" in stderr
    minimum, = (e for e in entries if e["field"] == "range_min_m")
    assert minimum["reason"] == "MJCF rangefinders have no minimum distance and return -1 on a miss"


def test_mujoco_3d_lidar_error_reports_compile_cost(sensor_rig, tmp_path):
    sensors = _sensor_config(tmp_path, "3d_lidar", samples=1800, channels=16,
                             min_angle_rad=-math.pi, max_angle_rad=math.pi,
                             vertical_min_angle_rad=-0.25, vertical_max_angle_rad=0.25,
                             range_min_m=0.2, range_max_m=7.5)
    with pytest.raises(ConvertError) as exc:
        convert_urdf(sensor_rig, tmp_path / "out", sensors=sensors)
    message = str(exc.value).splitlines()
    assert message[0] == (
        "UNSUPPORTED 3d_lidar 'front': MJCF has no multi-channel lidar; "
        "compiling individual rays scales quadratically (280 s for 1800 x 16 rays)"
    )
    assert message[1] == "Benchmark: https://github.com/ycpss91255-lab/asset_converter/issues/144"


def test_mujoco_lidar_accepts_1800_rays(sensor_rig, tmp_path):
    sensors = _lidar_config(tmp_path, 1800, 0, math.tau)
    path = convert_urdf(sensor_rig, tmp_path / "out", sensors=sensors)
    assert len(ET.parse(path).findall("./sensor/rangefinder")) == 1800


@pytest.mark.parametrize(("samples", "span"), [
    pytest.param(1801, math.tau, id="over-ray-limit"),
    pytest.param(4, 1.5 * math.pi, id="one-step-short-of-full-turn"),
])
def test_mujoco_lidar_rejects_invalid_scan(sensor_rig, tmp_path, samples, span):
    out = tmp_path / "out"
    sensors = _lidar_config(tmp_path, samples, 0, span)
    with pytest.raises(ConvertError):
        convert_urdf(sensor_rig, out, sensors=sensors)
    assert not out.exists()
