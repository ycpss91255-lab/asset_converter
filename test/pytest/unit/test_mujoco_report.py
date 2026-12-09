import json
import subprocess
import sys

import pytest


@pytest.fixture
def rig(tmp_path):
    urdf = tmp_path / "rig.urdf"
    urdf.write_text("""<robot name="rig">
  <link name="mount">
    <inertial><mass value="1"/>
      <inertia ixx="0.1" iyy="0.1" izz="0.1" ixy="0" ixz="0" iyz="0"/>
    </inertial>
    <collision><geometry><box size="1 1 1"/></geometry></collision>
  </link>
</robot>""")
    return urdf


@pytest.fixture(params=["camera", "depth_camera"])
def camera_config(request, tmp_path):
    sensors = tmp_path / "sensors.toml"
    settings = f"""schema_version = "1.0"
[[sensor]]
name = "front"
type = "{request.param}"
link = "mount"
update_rate_hz = 30
width_px = 640
height_px = 480
horizontal_fov_rad = 1.0
clip_near_m = 0.03
clip_far_m = 100
"""
    losses = {"update_rate_hz": 30, "clip_near_m": 0.03, "clip_far_m": 100}
    if request.param == "depth_camera":
        settings += "depth_min_m = 0.6\ndepth_max_m = 6.0\n"
        losses.update(depth_min_m=0.6, depth_max_m=6.0)
    sensors.write_text(settings)
    return sensors, losses


def _convert(urdf, out, *options):
    return subprocess.run(
        [sys.executable, "-m", "asset_converter", "model", urdf,
         "--target", "mujoco", "-o", out, *options],
        capture_output=True, text=True,
    )


def _unsupported(report, kind, name, field):
    entry, = (item for item in report["entries"]
              if (item["kind"], item["name"], item["field"]) == (kind, name, field))
    assert entry["status"] == "unsupported"
    assert entry["reason"].strip()
    return entry


def test_mujoco_camera_field_losses_are_reproducible(rig, camera_config, tmp_path):
    def check_key_order(pairs):
        keys = [key for key, _ in pairs]
        assert keys == sorted(keys)
        return dict(pairs)

    sensors, losses = camera_config
    reports = []
    for out in (tmp_path / "first", tmp_path / "second"):
        result = _convert(rig, out, "--sensors", sensors)
        assert result.returncode == 0, result.stderr
        raw = (out / "conversion_report.json").read_bytes()
        report = json.loads(raw, object_pairs_hook=check_key_order)
        assert report["target"] == "mujoco"
        assert len(report["entries"]) == len(losses)
        xml = (out / "rig.xml").read_text()
        for field, value in losses.items():
            entry = _unsupported(report, "sensor", "front", field)
            assert float(entry["value"]) == value
            assert (
                "conversion-loss: target=mujoco status=unsupported "
                f"field=sensor/front.{field} value={entry['value']} reason={entry['reason']}"
            ) in result.stderr.splitlines()
            assert entry["reason"] not in xml
        reports.append(raw)
    assert reports[0] == reports[1]


def test_mujoco_strict_rejects_camera_field_losses(rig, camera_config, tmp_path):
    out = tmp_path / "out"
    sensors, losses = camera_config
    result = _convert(rig, out, "--sensors", sensors, "--strict")
    assert result.returncode == 1, result.stderr
    for field in losses:
        assert f"field=sensor/front.{field} value=" in result.stderr
    assert result.stdout == ""
    assert not out.exists()


def test_mujoco_cli_rejects_named_3d_lidar_without_strict(rig, tmp_path):
    sensors = tmp_path / "sensors.toml"
    sensors.write_text("""schema_version = "1.0"
[[sensor]]
name = "body_imu"
type = "imu"
link = "mount"
update_rate_hz = 100

[[sensor]]
name = "scanner"
type = "3d_lidar"
link = "mount"
update_rate_hz = 10
samples = 360
channels = 16
min_angle_rad = -3.14
max_angle_rad = 3.14
vertical_min_angle_rad = -0.25
vertical_max_angle_rad = 0.25
range_min_m = 0.1
range_max_m = 50
""")
    out = tmp_path / "out"
    result = _convert(rig, out, "--sensors", sensors)
    assert result.returncode == 1, result.stderr
    assert result.stderr == (
        "error: UNSUPPORTED 3d_lidar 'scanner': MJCF has no multi-channel lidar; "
        "compiling individual rays scales quadratically (280 s for 1800 x 16 rays)\n"
        "Benchmark: https://github.com/ycpss91255-lab/asset_converter/issues/144\n"
    )
    assert result.stdout == ""
    assert not out.exists()


def test_mujoco_reports_unmapped_joint_velocity_limit(tmp_path):
    urdf = tmp_path / "arm.urdf"
    urdf.write_text("""<robot name="arm">
  <link name="base">
    <inertial><mass value="2.5"/>
      <inertia ixx="0.5" iyy="0.5" izz="0.5" ixy="0" ixz="0" iyz="0"/>
    </inertial>
  </link>
  <link name="arm">
    <inertial><mass value="1.25"/>
      <inertia ixx="0.1" iyy="0.1" izz="0.1" ixy="0" ixz="0" iyz="0"/>
    </inertial>
    <collision><geometry><box size="0.1 0.2 0.3"/></geometry></collision>
  </link>
  <joint name="elbow" type="revolute">
    <parent link="base"/><child link="arm"/><axis xyz="0 1 0"/>
    <limit lower="-1" upper="1" effort="10" velocity="2.5"/>
  </joint>
</robot>""")
    out = tmp_path / "out"
    result = _convert(urdf, out)
    assert result.returncode == 0, result.stderr
    report = json.loads((out / "conversion_report.json").read_bytes())
    assert float(_unsupported(report, "joint", "elbow", "velocity")["value"]) == 2.5


def test_mujoco_strict_writes_empty_report_for_mapped_friction(rig, tmp_path):
    contact = tmp_path / "contact.toml"
    contact.write_text('schema_version = "1.0"\n[[link]]\nlink = "mount"\nfriction = 0.9\n')
    out = tmp_path / "out"
    out.mkdir()
    path = out / "conversion_report.json"
    path.write_text('{"entries":[{"name":"previous"}],"target":"mujoco"}')

    result = _convert(rig, out, "--contact", contact, "--strict")
    assert result.returncode == 0, result.stderr
    assert "conversion-loss:" not in result.stderr
    assert (out / "rig.xml").is_file()
    report = json.loads(path.read_bytes())
    assert report["target"] == "mujoco"
    assert report["entries"] == []
