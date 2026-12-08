import math
import subprocess
import sys

import pytest
from pxr import Usd, UsdPhysics

from asset_converter.cli import main

_INERTIAL = (
    '<inertial><mass value="1"/>'
    '<inertia ixx="1" ixy="0" ixz="0" iyy="1" iyz="0" izz="1"/></inertial>'
)
_URDF = f"""<?xml version="1.0"?>
<robot name="r">
  <link name="base_link">{_INERTIAL}</link>
  <link name="a">{_INERTIAL}</link>
  <joint name="rj" type="revolute"><parent link="base_link"/><child link="a"/>
    <axis xyz="0 0 1"/><limit lower="-1" upper="1" effort="10" velocity="1"/>
  </joint>
</robot>"""


@pytest.fixture
def urdf(tmp_path):
    p = tmp_path / "r.urdf"
    p.write_text(_URDF)
    return p


def test_model_isaac_success(urdf, tmp_path, capsys):
    out = tmp_path / "out"
    assert main(["model", str(urdf), "--target", "isaac", "-o", str(out)]) == 0
    assert (out / "r.usda").is_file()
    assert str(out / "r.usda") in capsys.readouterr().out


def test_model_with_actuation_toml(urdf, tmp_path):
    toml = tmp_path / "act.toml"
    toml.write_text(
        'schema_version = "1.0"\n[[joint]]\njoint = "rj"\nmode = "position"\n'
        "kp_Nm_rad = 100\nkd_Nms_rad = 4\n"
    )
    out = tmp_path / "out"
    rc = main(["model", str(urdf), "--target", "isaac", "-o", str(out),
               "--actuation", str(toml)])
    assert rc == 0
    stage = Usd.Stage.Open(str(out / "r.usda"))
    prims = [p for p in stage.Traverse() if p.GetName() == "rj"
             and "PhysicsDriveAPI:angular" in p.GetAppliedSchemas()]
    assert len(prims) == 1
    drive = UsdPhysics.DriveAPI(prims[0], "angular")
    assert drive.GetStiffnessAttr().Get() == pytest.approx(100 * math.pi / 180)
    assert drive.GetDampingAttr().Get() == pytest.approx(4 * math.pi / 180)


def test_model_bad_toml_exit1_no_traceback(urdf, tmp_path, capsys):
    toml = tmp_path / "act.toml"
    toml.write_text("not = [valid")
    out = tmp_path / "out"
    rc = main(["model", str(urdf), "--target", "isaac", "-o", str(out),
               "--actuation", str(toml)])
    err = capsys.readouterr().err
    assert rc == 1
    assert "act.toml" in err
    assert "Traceback" not in err
    assert not out.exists()


def test_model_bad_urdf_exit1(tmp_path, capsys):
    bad = tmp_path / "bad.urdf"
    bad.write_text("<robot")
    out = tmp_path / "out"
    rc = main(["model", str(bad), "--target", "isaac", "-o", str(out)])
    err = capsys.readouterr().err
    assert rc == 1
    assert "Traceback" not in err
    assert not out.exists()


def test_model_missing_urdf_exit1(tmp_path, capsys):
    rc = main(["model", str(tmp_path / "nope.urdf"), "--target", "isaac",
               "-o", str(tmp_path / "out")])
    assert rc == 1
    assert "nope.urdf" in capsys.readouterr().err


def test_gazebo_not_implemented_exit2_no_output(urdf, tmp_path, capsys):
    out = tmp_path / "out"
    rc = main(["model", str(urdf), "--target", "gazebo", "-o", str(out)])
    err = capsys.readouterr().err
    assert rc == 2
    assert "gazebo" in err
    assert not out.exists()


def test_target_required_exit2(urdf, tmp_path):
    assert main(["model", str(urdf), "-o", str(tmp_path / "out")]) == 2


def test_output_required_exit2(urdf):
    assert main(["model", str(urdf), "--target", "isaac"]) == 2


def test_unknown_target_exit2(urdf, tmp_path):
    assert main(["model", str(urdf), "--target", "unknown",
                 "-o", str(tmp_path / "out")]) == 2


def test_no_subcommand_exit2():
    assert main([]) == 2


@pytest.mark.parametrize("bad", ["noequals", "=path", "name="])
def test_package_bad_format_exit2(urdf, tmp_path, bad, capsys):
    out = tmp_path / "out"
    rc = main(["model", str(urdf), "--target", "isaac", "-o", str(out),
               "--package", bad])
    assert rc == 2
    assert "--package" in capsys.readouterr().err
    assert not out.exists()


def test_package_repeatable_and_passed(urdf, tmp_path, monkeypatch):
    import asset_converter.cli as cli

    seen = {}

    def fake(urdf_path, out_dir, packages=None, **kw):
        seen["packages"] = dict(packages)
        seen.update(kw)
        return out_dir

    monkeypatch.setattr(cli, "convert_urdf", fake)
    rc = main(["model", str(urdf), "--target", "isaac", "-o", str(tmp_path / "o"),
               "--package", "a=/x/a", "--package", "b=/x/b=c",
               "--sensors", "s.toml", "--contact", "c.toml"])
    assert rc == 0
    assert seen["packages"] == {"a": "/x/a", "b": "/x/b=c"}
    assert seen["sensors"] == "s.toml"
    assert seen["contact"] == "c.toml"
    assert seen["actuation"] is None


def test_python_dash_m_gazebo_exit2(urdf, tmp_path):
    r = subprocess.run(
        [sys.executable, "-m", "asset_converter", "model", str(urdf),
         "--target", "gazebo", "-o", str(tmp_path / "o")],
        capture_output=True, text=True,
    )
    assert r.returncode == 2
    assert "gazebo" in r.stderr
    assert not (tmp_path / "o").exists()


def test_python_dash_m_isaac_success(urdf, tmp_path):
    out = tmp_path / "o"
    r = subprocess.run(
        [sys.executable, "-m", "asset_converter", "model", str(urdf),
         "--target", "isaac", "-o", str(out)],
        capture_output=True, text=True,
    )
    assert r.returncode == 0, r.stderr
    assert (out / "r.usda").is_file()
    assert str(out / "r.usda") in r.stdout
