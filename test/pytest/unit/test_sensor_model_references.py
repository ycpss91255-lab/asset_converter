"""Schema 1.1 sensor mounts use the model catalog selected by the caller."""

import xml.etree.ElementTree as ET
from contextvars import ContextVar
from pathlib import Path

import pytest
from pxr import Usd

from asset_converter.cli import main
from asset_converter.convert import convert_model
from asset_converter.frontends import sensors as sensors_module
from asset_converter.frontends.sensors import SensorsError, load_sensors


_FIXTURES = Path(__file__).resolve().parents[1] / "fixtures"
_RIG = _FIXTURES / "sensor_ref"
_ROOT = _FIXTURES / "sensor_models"
_MODEL = "sensor/realsense/d455"


def _model_cli(target, sensors, output, *options):
    return main([
        "model", str(_RIG / "rig.urdf.xacro"), "--xacro-arg", "name:=front_cam",
        "--target", target, "--sensors", str(sensors), "-o", str(output), *options,
    ])


def _output_tree(output):
    return {
        path.relative_to(output): path.read_bytes() if path.is_file() else None
        for path in output.rglob("*")
    }


@pytest.mark.parametrize("target", ["isaac", "gazebo", "mujoco"])
def test_d455_reference_matches_inline_output_on_expanded_link(tmp_path, capsys, target):
    legacy = tmp_path / "legacy"
    referenced = tmp_path / "referenced"
    rc = _model_cli(target, _RIG / "sensors-1.0.toml", legacy)
    captured = capsys.readouterr()
    assert rc == 0, captured.err
    rc = _model_cli(target, _RIG / "sensors-1.1.toml", referenced, "--sensor-root", str(_ROOT))
    captured = capsys.readouterr()
    assert rc == 0, captured.err
    assert _output_tree(referenced) == _output_tree(legacy)

    product = Path(captured.out.splitlines()[-1])
    assert product.is_relative_to(referenced)
    if target == "isaac":
        stage = Usd.Stage.Open(str(product))
        assert any(p.GetTypeName() == "Camera" and p.GetName() == "front_cam"
                   and p.GetParent().GetName() == "front_cam_link" for p in stage.Traverse())
    elif target == "gazebo":
        path = "./model/link[@name='front_cam_link']/sensor[@name='front_cam'][@type='depth_camera']"
        assert ET.parse(product).find(path) is not None
    else:
        path = "./worldbody//body[@name='front_cam_link']/camera[@name='front_cam']"
        assert ET.parse(product).find(path) is not None


def _mount(name="front_cam", link="front_cam_link", model=_MODEL, extra=""):
    return f'[[sensor]]\nname = "{name}"\nlink = "{link}"\nmodel = "{model}"\n{extra}\n'


def _manifest(tmp_path, *mounts):
    path = tmp_path / "sensors.toml"
    path.write_text('schema_version = "1.1"\n' + "".join(mounts))
    return path


def test_convert_model_does_not_reuse_sensor_root(tmp_path):
    urdf = _RIG / "rig.urdf.xacro"
    sensors = _RIG / "sensors-1.1.toml"
    xacro_args = {"name": "front_cam"}
    product = convert_model("gazebo", urdf, tmp_path / "first", sensors=sensors,
                            xacro_args=xacro_args, sensor_root=_ROOT)
    assert product.is_file()

    with pytest.raises(SensorsError) as exc:
        convert_model("gazebo", urdf, tmp_path / "second", sensors=sensors,
                      xacro_args=xacro_args)
    assert f"sensor model not found: {_MODEL} (pass --sensor-root)" in str(exc.value)


def test_validate_resolves_sensor_model_for_gazebo(tmp_path, capsys):
    sensors = _manifest(tmp_path, _mount(link="camera_link"))
    rc = main(["validate", str(_RIG / "rig.urdf.xacro"), "--target", "gazebo",
               "--sensors", str(sensors), "--sensor-root", str(_ROOT)])
    assert rc == 0, capsys.readouterr().err


def test_sensors_module_has_no_implicit_catalog():
    assert not hasattr(sensors_module, "sensor_catalog")
    assert not any(isinstance(value, ContextVar) for value in vars(sensors_module).values())


def test_reused_model_preserves_mounts_spec_and_extras(tmp_path):
    root = tmp_path / "catalog"
    model = "sensor/example/imu"
    spec = root / model / "config" / "sensor.toml"
    spec.parent.mkdir(parents=True)
    spec.write_text('type = "imu"\nupdate_rate_hz = 125\n[extras]\nnoise = 0.007\n')
    path = _manifest(tmp_path, _mount("front_imu", "base", model), _mount("rear_imu", "mast", model))
    sensors = load_sensors(path, {"base", "mast"}, sensor_root=root)
    assert [(s.name, s.link) for s in sensors] == [("front_imu", "base"), ("rear_imu", "mast")]
    for sensor in sensors:
        assert (sensor.type, sensor.update_rate_hz) == ("imu", 125)
        assert dict(sensor.spec) == {}
        assert dict(sensor.extras) == {"noise": 0.007}


def test_model_file_uses_schema_1_0_field_validation(tmp_path):
    root = tmp_path / "catalog"
    relative = Path(_MODEL) / "config" / "sensor.toml"
    spec = root / relative
    spec.parent.mkdir(parents=True)
    valid = (_ROOT / relative).read_text()
    spec.write_text(valid.replace("width_px = 640", "width_px = 0") + "serial_number = 42\n")
    with pytest.raises(SensorsError) as exc:
        load_sensors(_RIG / "sensors-1.1.toml", {"front_cam_link"}, sensor_root=root)
    assert "width_px" in str(exc.value)
    assert "serial_number" in str(exc.value)


@pytest.mark.parametrize(("mount", "needles"), [
    (_mount(extra='type = "depth_camera"'), ("type",)),
    (_mount(extra="update_rate_hz = 15"), ("update_rate_hz",)),
    (_mount(extra="width_px = 640"), ("width_px",)),
    (_mount(extra="extras = {}"), ("extras",)),
    (_mount(model="sensor/absent"), ("absent", "sensor.toml")),
    (_mount(link="absent_link"), ("absent_link",)),
], ids=["type", "rate", "resolution", "extras", "missing-file", "missing-link"])
def test_invalid_mount_reports_error_before_output(tmp_path, capsys, mount, needles):
    out = tmp_path / "out"
    rc = _model_cli("gazebo", _manifest(tmp_path, mount), out, "--sensor-root", str(_ROOT))
    error = capsys.readouterr().err
    assert rc == 1, error
    for needle in needles:
        assert needle in error
    assert not out.exists()


def test_reports_all_reference_errors_in_one_conversion(tmp_path, capsys):
    sensors = _manifest(tmp_path, _mount(extra="depth_min_m = 0.6"),
                        _mount(name="rear_cam", link="rear_cam_link", model="sensor/absent"))
    out = tmp_path / "out"
    rc = _model_cli("gazebo", sensors, out, "--sensor-root", str(_ROOT))
    error = capsys.readouterr().err
    assert rc == 1, error
    for needle in ("depth_min_m", "sensor.toml", "absent", "rear_cam_link"):
        assert needle in error
    assert not out.exists()


def test_schema_1_1_requires_model_even_with_complete_inline_spec(tmp_path):
    path = tmp_path / "sensors.toml"
    inline = (_RIG / "sensors-1.0.toml").read_text()
    path.write_text(inline.replace('schema_version = "1.0"', 'schema_version = "1.1"'))
    with pytest.raises(SensorsError, match=r"\bmodel\b"):
        load_sensors(path, {"front_cam_link"})
