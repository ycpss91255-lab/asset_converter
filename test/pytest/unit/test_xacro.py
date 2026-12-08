import shutil
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest
from pxr import Usd, UsdPhysics

from asset_converter.cli import main
from asset_converter.convert import ConvertError, convert_urdf


@pytest.fixture
def rig(tmp_path):
    fixtures = Path(__file__).parents[1] / "fixtures"
    source = shutil.copytree(fixtures / "xacro", tmp_path / "source")
    shutil.copyfile(fixtures / "simready" / "base_visual.obj", source / "base_visual.obj")
    return source / "robot.urdf.xacro"


@pytest.mark.parametrize(("target", "filename", "override"), [
    ("isaac", "robot.urdf.xacro", True),
    ("gazebo", "robot.xacro", True),
    ("mujoco", "robot.urdf.xacro", True),
    ("mujoco", "robot.xacro", False),
])
def test_model_converts_xacro_sensor_mount(rig, tmp_path, target, filename, override, capsys):
    source = rig.rename(rig.with_name(filename))
    out = tmp_path / "out"
    args = ["model", str(source), "--target", target, "-o", str(out),
            "--package", "rig_description=platform", "--package", "sensor_description=sensors"]
    if override:
        args.extend(["--xacro-arg", "position:=rear", "--xacro-arg", "device:=lidar"])
    joint = "rear_lidar_tilt" if override else "front_camera_tilt"

    rc = main(args)
    captured = capsys.readouterr()
    assert rc == 0, captured.err
    product = Path(captured.out.strip().splitlines()[-1])
    assert product.is_relative_to(out) and product.is_file()
    if target == "isaac":
        stage = Usd.Stage.Open(str(product))
        assert any(p.GetName() == joint and p.IsA(UsdPhysics.RevoluteJoint)
                   for p in stage.Traverse())
    elif target == "gazebo":
        assert ET.parse(product).find(f"./model/joint[@name='{joint}']") is not None
    else:
        assert ET.parse(product).find(f"./worldbody//joint[@name='{joint}']") is not None
    assert not list(source.parent.rglob("*.urdf"))


@pytest.mark.parametrize(("missing", "packages"), [
    ("rig_description", {"sensor_description": "sensors"}),
    ("sensor_description", {"rig_description": "platform"}),
])
def test_unmapped_xacro_include_raises_convert_error(rig, tmp_path, missing, packages):
    out = tmp_path / "out"
    with pytest.raises(ConvertError, match=missing) as exc:
        convert_urdf(rig, out, packages=packages)
    assert "unexpanded xacro" not in str(exc.value)
    assert not out.exists()


def test_preflight_reports_missing_mesh_from_xacro_include(rig, tmp_path, capsys):
    rig.with_name("base_visual.obj").unlink()
    out = tmp_path / "out"
    rc = main(["model", str(rig), "--target", "gazebo", "-o", str(out),
               "--package", "rig_description=platform", "--package", "sensor_description=sensors"])
    err = capsys.readouterr().err
    assert rc == 1, err
    assert "mesh file not found" in err and "base_visual.obj" in err
    assert not out.exists()


def test_unknown_xacro_macro_exits_one_before_output(tmp_path, capsys):
    source = tmp_path / "bad.xacro"
    source.write_text(
        '<robot name="rig" xmlns:xacro="http://www.ros.org/wiki/xacro">'
        '<link name="base"/><xacro:missing_mount/></robot>'
    )
    out = tmp_path / "out"
    rc = main(["model", str(source), "--target", "mujoco", "-o", str(out)])
    err = capsys.readouterr().err
    assert rc == 1, err
    assert "missing_mount" in err
    assert "Traceback" not in err
    assert not out.exists()
