import math
import shutil
import subprocess
import tomllib
import xml.etree.ElementTree as ET
from dataclasses import replace
from pathlib import Path

import pytest

from asset_converter.convert import ConvertError, convert_model
from asset_converter.frontends.sensors import load_sensors
from asset_converter.backends.gazebo.sensors import preserve_sensor_mounts, write_sensors
from asset_converter.ir.model import Sensor
from asset_converter.loss_report import LossReport


SENSORS = Path(__file__).resolve().parents[1] / "fixtures" / "gazebo" / "sensors.toml"
REQUIRES_GZ = pytest.mark.skipif(shutil.which("gz") is None, reason="gz is missing from PATH")


@pytest.fixture
def sensor_arm(gazebo_model):
    # The base fixture pre-preserves this joint. A sensor config must work on
    # an ordinary URDF where sdformat would otherwise reduce mount to a frame.
    tree = ET.parse(gazebo_model)
    robot = tree.getroot()
    robot.remove(robot.find("gazebo[@reference='mount_joint']"))
    tree.write(gazebo_model)
    return gazebo_model


@REQUIRES_GZ
def test_model_writes_each_sensor_in_its_urdf_link_frame(sensor_arm, tmp_path):
    original = sensor_arm.read_bytes()
    out = tmp_path / "out"
    product = convert_model("gazebo", sensor_arm, out, sensors=SENSORS)

    assert sensor_arm.read_bytes() == original
    root = ET.parse(product).getroot()
    model, = root.findall("model")
    assert root.find("world") is None
    assert list(out.rglob("*.sdf")) == [product]
    assert not list(out.rglob("*.world"))

    with SENSORS.open("rb") as stream:
        entries = tomllib.load(stream)["sensor"]
    assert len(model.findall(".//sensor")) == len(entries)
    assert model.findtext("joint[@name='mount_joint'][@type='fixed']/child") == "mount"
    for entry in entries:
        name, link = entry["name"], entry["link"]
        sensor, = model.findall(f"link[@name='{link}']/sensor[@name='{name}']")
        kind = entry["type"]
        expected_type = "gpu_lidar" if kind in ("2d_lidar", "3d_lidar") else kind
        assert sensor.attrib["type"] == expected_type, name
        assert float(sensor.findtext("update_rate")) == entry["update_rate_hz"], name
        assert sensor.findtext("always_on") in {"1", "true"}, name
        topic = sensor.findtext("topic")
        assert topic and topic.removeprefix("/") == f"{model.attrib['name']}/{name}", name
        if kind in ("camera", "depth_camera"):
            assert int(sensor.findtext("camera/image/width")) == entry["width_px"], name
            assert int(sensor.findtext("camera/image/height")) == entry["height_px"], name
        if expected_type == "gpu_lidar":
            horizontal = sensor.find("lidar/scan/horizontal")
            assert int(horizontal.findtext("samples")) == entry["samples"]
            assert float(horizontal.findtext("min_angle")) == entry["min_angle_rad"]
            last_ray = entry["min_angle_rad"] + math.tau - math.tau / entry["samples"]
            assert float(horizontal.findtext("max_angle")) == pytest.approx(last_ray)
        pose = sensor.find("pose")
        assert pose is None or (
            pose.get("relative_to", link) in ("", link)
            and [float(v) for v in pose.text.split()] == pytest.approx([0] * 6, abs=1e-9)
        ), name


@REQUIRES_GZ
@pytest.mark.parametrize(("kind", "path", "field"), [
    ("camera", "camera/horizontal_fov", "horizontal_fov_rad"),
    ("camera", "camera/clip/near", "clip_near_m"),
    ("camera", "camera/clip/far", "clip_far_m"),
    ("depth_camera", "camera/horizontal_fov", "horizontal_fov_rad"),
    ("depth_camera", "camera/clip/near", "clip_near_m"),
    ("depth_camera", "camera/clip/far", "clip_far_m"),
    ("3d_lidar", "lidar/scan/vertical/samples", "channels"),
    ("3d_lidar", "lidar/scan/vertical/min_angle", "vertical_min_angle_rad"),
    ("3d_lidar", "lidar/scan/vertical/max_angle", "vertical_max_angle_rad"),
    ("3d_lidar", "lidar/range/min", "range_min_m"),
    ("3d_lidar", "lidar/range/max", "range_max_m"),
])
def test_sensor_field_survives_gz_sdf_print(sensor_arm, tmp_path, kind, path, field):
    with SENSORS.open("rb") as stream:
        entry, = [s for s in tomllib.load(stream)["sensor"] if s["type"] == kind]
    product = convert_model("gazebo", sensor_arm, tmp_path / "out", sensors=SENSORS)
    printed = subprocess.run(
        ["gz", "sdf", "-p", product], check=True, capture_output=True, timeout=30,
    )
    element = f"model/link[@name='{entry['link']}']/sensor[@name='{entry['name']}']/{path}"
    for root in (ET.parse(product).getroot(), ET.fromstring(printed.stdout)):
        value = root.findtext(element)
        assert value is not None, element
        assert float(value) == pytest.approx(entry[field]), element


def test_single_channel_lidar_preserves_vertical_endpoints():
    # With one sample, the horizontal wrap rule would collapse any positive
    # span to its minimum. The vertical scan must keep both configured bounds.
    lidar, = [sensor for sensor in load_sensors(SENSORS) if sensor.type == "3d_lidar"]
    lidar = replace(lidar, spec={**lidar.spec, "channels": 1}, extras=dict(lidar.extras))
    model = ET.Element("model", name="arm")
    link = ET.SubElement(model, "link", name=lidar.link)
    write_sensors(model, (lidar,), LossReport("gazebo"))

    vertical = link.find("sensor/lidar/scan/vertical")
    assert vertical is not None
    assert float(vertical.findtext("min_angle")) == lidar.spec["vertical_min_angle_rad"]
    assert float(vertical.findtext("max_angle")) == lidar.spec["vertical_max_angle_rad"]


def test_preserve_mount_keeps_same_named_link_and_joint_extensions_distinct(gazebo_model):
    robot = ET.parse(gazebo_model).getroot()
    robot.find("joint[@name='mount_joint']").set("name", "mount")
    joint_extension = robot.find("gazebo[@reference='mount_joint']")
    joint_extension.set("reference", "mount")
    joint_extension.find("preserveFixedJoint").text = "false"
    # Both extensions reference "mount". The material belongs to the link.
    link_extension = ET.SubElement(robot, "gazebo", reference="mount")
    ET.SubElement(link_extension, "material").text = "Gazebo/Blue"

    preserve_sensor_mounts(robot, (Sensor("body_imu", "imu", "mount", 125),))

    assert link_extension.findtext("material") == "Gazebo/Blue"
    assert link_extension.find("preserveFixedJoint") is None
    assert joint_extension.findtext("preserveFixedJoint") == "true"


@REQUIRES_GZ
def test_parser_dropping_sensor_mount_aborts_conversion(sensor_arm, tmp_path, monkeypatch):
    from asset_converter.backends.gazebo import model as gazebo

    run_gz_sdf = gazebo._gz_sdf

    def ignore_preserve_hint(option, path):
        # Parse the original URDF to reproduce the SDF returned when sdformat
        # silently ignores the hint. "mount" then exists only as a frame.
        return run_gz_sdf(option, sensor_arm if option == "-p" else path)

    monkeypatch.setattr(gazebo, "_gz_sdf", ignore_preserve_hint)
    out = tmp_path / "out"
    with pytest.raises(ConvertError, match="did not preserve link 'mount' for sensor 'front_rgb'"):
        convert_model("gazebo", sensor_arm, out, sensors=SENSORS)
    assert not out.exists()


@REQUIRES_GZ
def test_depth_bounds_report_gazebo_losses_and_stay_out_of_sdf(sensor_arm, tmp_path, capsys):
    product = convert_model("gazebo", sensor_arm, tmp_path / "out", sensors=SENSORS)

    losses = [s for s in capsys.readouterr().err.splitlines() if s.startswith("conversion-loss:")]
    assert losses == [
        f"conversion-loss: target=gazebo status=unsupported field=sensor/front_depth.{field} "
        f"value={value} reason=no-official-sdf-element"
        for field, value in [("depth_max_m", 8.5), ("depth_min_m", 0.6)]
    ]
    depth = ET.parse(product).find(".//sensor[@name='front_depth']")
    assert depth is not None
    assert float(depth.findtext("camera/clip/near")) == pytest.approx(0.04)
    assert float(depth.findtext("camera/clip/far")) == pytest.approx(20)
    for element in depth.iter():
        assert element.tag not in {"depth_min_m", "depth_max_m"}
        assert not {"depth_min_m", "depth_max_m"}.intersection(element.attrib)
    # The valid measurement interval must not be repurposed as a clipping plane.
    for plane in depth.findall(".//clip/near") + depth.findall(".//clip/far"):
        assert float(plane.text) not in (0.6, 8.5)


@REQUIRES_GZ
def test_strict_sensor_loss_preserves_previous_model(sensor_arm, tmp_path):
    out = tmp_path / "out"
    previous = out / "arm" / "model.sdf"
    previous.parent.mkdir(parents=True)
    previous.write_text("previous model")

    with pytest.raises(ConvertError, match=r"strict conversion failed \(reported losses: 2\)"):
        convert_model("gazebo", sensor_arm, out, sensors=SENSORS, strict=True)
    assert previous.read_text() == "previous model"
    assert set(out.rglob("*")) == {previous.parent, previous}


@pytest.mark.parametrize(("samples", "span", "expected_span"), [
    pytest.param(360, math.tau, math.tau - math.tau / 360, id="full"),
    pytest.param(720, math.tau - 0.003, math.tau - math.tau / 720, id="within-one-step"),
    pytest.param(360, math.tau - 0.02, math.tau - 0.02, id="just-outside-one-step"),
    pytest.param(181, math.pi, math.pi, id="partial"),
])
def test_horizontal_scan_max_angle_preserves_sampling_interval(samples, span, expected_span):
    from asset_converter.backends.gazebo.sensors import horizontal_scan_max_angle

    minimum = -0.75
    maximum = horizontal_scan_max_angle(minimum, minimum + span, samples)
    assert maximum == pytest.approx(minimum + expected_span, abs=1e-12)


@pytest.mark.parametrize("span", [0, -0.1, math.tau + 0.1], ids=["zero", "reversed", "over-turn"])
def test_horizontal_scan_max_angle_rejects_invalid_span(span):
    from asset_converter.backends.gazebo.sensors import horizontal_scan_max_angle

    with pytest.raises(ValueError, match="invalid horizontal lidar span"):
        horizontal_scan_max_angle(0.0, span, 360)
