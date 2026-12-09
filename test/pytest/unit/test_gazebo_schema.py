import re
import subprocess
import xml.etree.ElementTree as ET
from collections import defaultdict, deque
from pathlib import Path

import pytest

from asset_converter.convert import convert_model


FIXTURES = Path(__file__).resolve().parents[1] / "fixtures"
SENSOR = "sdf/model/link/sensor"
SURFACE = "sdf/model/link/collision/surface"
PLUGIN = "sdf/model/plugin"
# Converter-authored SDFormat 1.10 paths and gz-sim drive plugin parameters.
ALLOWED_ADDITIONS = {
    PLUGIN, f"{PLUGIN}/@filename", f"{PLUGIN}/@name", f"{PLUGIN}/joint_name",
    f"{PLUGIN}/p_gain", f"{PLUGIN}/i_gain", f"{PLUGIN}/d_gain",
    f"{PLUGIN}/use_force_commands", f"{PLUGIN}/cmd_min", f"{PLUGIN}/cmd_max",
    SURFACE, f"{SURFACE}/friction", f"{SURFACE}/friction/ode",
    f"{SURFACE}/friction/ode/mu", f"{SURFACE}/friction/ode/mu2",
    SENSOR, f"{SENSOR}/@name", f"{SENSOR}/@type",
    f"{SENSOR}/always_on", f"{SENSOR}/update_rate", f"{SENSOR}/topic",
    f"{SENSOR}/camera", f"{SENSOR}/camera/horizontal_fov", f"{SENSOR}/camera/clip",
    f"{SENSOR}/camera/clip/near", f"{SENSOR}/camera/clip/far",
    f"{SENSOR}/camera/image", f"{SENSOR}/camera/image/width", f"{SENSOR}/camera/image/height",
    f"{SENSOR}/lidar", f"{SENSOR}/lidar/scan", f"{SENSOR}/lidar/scan/horizontal",
    f"{SENSOR}/lidar/scan/horizontal/samples", f"{SENSOR}/lidar/scan/horizontal/resolution",
    f"{SENSOR}/lidar/scan/horizontal/min_angle", f"{SENSOR}/lidar/scan/horizontal/max_angle",
    f"{SENSOR}/lidar/scan/vertical", f"{SENSOR}/lidar/scan/vertical/samples",
    f"{SENSOR}/lidar/scan/vertical/min_angle", f"{SENSOR}/lidar/scan/vertical/max_angle",
    f"{SENSOR}/lidar/range", f"{SENSOR}/lidar/range/min", f"{SENSOR}/lidar/range/max",
}


def _assert_allowed_additions(original, actual, path="sdf"):
    if original is None:
        assert path in ALLOWED_ADDITIONS, path
    for name in actual.attrib:
        if original is None or name not in original.attrib:
            attribute = f"{path}/@{name}"
            assert attribute in ALLOWED_ADDITIONS, attribute

    # Match children within their own link, joint, or collision. Consume each
    # parser node once so a duplicate cannot inherit its sibling's exemption.
    children = defaultdict(deque)
    if original is not None:
        for child in original:
            children[child.tag, child.get("name")].append(child)
    for child in actual:
        matches = children[child.tag, child.get("name")]
        _assert_allowed_additions(matches.popleft() if matches else None,
                                  child, f"{path}/{child.tag}")


@pytest.mark.parametrize(("urdf", "config"), [
    *(pytest.param(path, {}, id=path.relative_to(FIXTURES).as_posix())
      for path in sorted(FIXTURES.rglob("*.urdf"))),
    pytest.param(FIXTURES / "gazebo/arm.urdf", {"sensors": FIXTURES / "gazebo/sensors.toml"}, id="arm-sensors"),
    pytest.param(FIXTURES / "gazebo/arm.urdf", {"actuation": FIXTURES / "gazebo/actuation.toml"}, id="arm-drive"),
])
def test_converted_fixture_passes_sdf_check_and_whitelist(urdf, config, tmp_path):
    parsed = subprocess.run(
        ["gz", "sdf", "-p", urdf], check=True, capture_output=True, timeout=30,
    )
    product = convert_model("gazebo", urdf, tmp_path / "out", **config)
    checked = subprocess.run(
        ["gz", "sdf", "-k", product], capture_output=True, text=True, timeout=30,
    )
    diagnostics = re.sub(r"\x1b\[[0-9;]*m", "", checked.stdout + "\n" + checked.stderr)
    assert checked.returncode == 0, diagnostics
    assert "Valid." in checked.stdout.splitlines(), diagnostics
    assert not re.search(r"\b(?:warn(?:ing)?|wrn|err(?:or)?)\b", diagnostics, re.I), diagnostics
    actual = ET.parse(product).getroot()
    if "actuation" in config:
        assert actual.findtext("model/plugin/joint_name") == "elbow"
    _assert_allowed_additions(ET.fromstring(parsed.stdout), actual)


def test_whitelist_accepts_camera_image_dimensions():
    sensor = ET.fromstring(
        '<sensor name="front_rgb" type="camera"><camera><image>'
        '<width>640</width><height>480</height>'
        '</image></camera></sensor>'
    )
    _assert_allowed_additions(None, sensor, SENSOR)


@pytest.mark.parametrize(("field", "path"), [
    ("servo_gain", f"{SENSOR}/servo_gain"),
    ("@sample_mode", f"{SENSOR}/@sample_mode"),
    ("mu2", f"{SENSOR}/mu2"),
])
def test_whitelist_rejects_unlisted_addition(field, path):
    original = ET.fromstring('<sdf><model name="arm"><link name="mount"/></model></sdf>')
    actual = ET.fromstring(ET.tostring(original))
    sensor = ET.SubElement(actual.find("model/link"), "sensor", name="imu", type="imu")
    if field.startswith("@"):
        sensor.set(field[1:], "custom")
    else:
        ET.SubElement(sensor, field).text = "1"
    with pytest.raises(AssertionError, match=re.escape(path)):
        _assert_allowed_additions(original, actual)
