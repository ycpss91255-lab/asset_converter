"""Unit plausibility at the shared preflight and model CLI entry points."""

import json
from pathlib import Path

import pytest
import trimesh

from asset_converter.cli import main
from asset_converter.preflight import PreflightError, check_urdf


_TARGETS = ("isaac", "gazebo", "mujoco")


def _mesh(filename, scale=None, kind="visual"):
    attr = "" if scale is None else f' scale="{scale}"'
    return f'<{kind}><geometry><mesh filename="{filename}"{attr}/></geometry></{kind}>'


def _inertial(mass):
    return (
        f'<inertial><mass value="{mass}"/>'
        '<inertia ixx="1" ixy="0" ixz="0" iyy="1" iyz="0" izz="1"/></inertial>'
    )


def _robot(tmp_path, link_contents):
    urdf = tmp_path / "rig.urdf"
    urdf.write_text(f'<robot name="rig"><link name="housing">{link_contents}</link></robot>')
    return urdf


def test_millimetre_stl_requires_scale_to_metres(tmp_path):
    package = tmp_path / "cad"
    package.mkdir()
    trimesh.creation.box(extents=(120, 80, 60)).export(package / "cover.stl")
    uri = "package://parts/cover.stl"
    packages = {"parts": package}

    corrected = _robot(tmp_path, _mesh(uri, "0.001 0.001 0.001"))
    check_urdf(corrected, packages)

    with pytest.raises(PreflightError) as caught:
        check_urdf(_robot(tmp_path, _mesh(uri)), packages)
    problem, = caught.value.problems
    assert "cover.stl" in problem
    assert "mm" in problem.lower() or "millimet" in problem.lower()
    assert "scale" in problem.lower() and "0.001" in problem


@pytest.mark.parametrize(("accepted", "rejected"), [
    ("1 50 1", "1 50.1 1"),
    ("0.0005 0.0005 0.001", "0.0005 0.0005 0.0009"),
], ids=["any-axis-over-50m", "all-axes-under-1mm"])
def test_mesh_bounds_use_scaled_axis_extents(tmp_path, accepted, rejected):
    box = trimesh.creation.box()
    box.apply_translation((300, 0, 0))
    box.export(tmp_path / "panel.obj")
    check_urdf(_robot(tmp_path, _mesh("panel.obj", accepted)))

    with pytest.raises(PreflightError, match="panel[.]obj"):
        check_urdf(_robot(tmp_path, _mesh("panel.obj", rejected)))


def test_collada_visual_uses_mesh_scale(tmp_path):
    fixtures = Path(__file__).resolve().parents[1] / "fixtures"
    mesh = fixtures / "dae" / "red_cube.dae"
    check_urdf(_robot(tmp_path, _mesh(mesh)))
    with pytest.raises(PreflightError, match="red_cube[.]dae"):
        check_urdf(_robot(tmp_path, _mesh(mesh, "100 1 1")))


def test_link_mass_upper_limit_without_mesh(tmp_path):
    check_urdf(_robot(tmp_path, _inertial(10000)))
    with pytest.raises(PreflightError, match="housing"):
        check_urdf(_robot(tmp_path, _inertial(10001)))


def test_link_mass_is_checked_against_scaled_collision_size(tmp_path):
    trimesh.creation.box().export(tmp_path / "shell.stl")
    # Both masses are below the absolute limit. A 2 mm cube cannot weigh 1000 kg.
    mesh = _mesh("shell.stl", "0.002 0.002 0.002", kind="collision")
    check_urdf(_robot(tmp_path, _inertial(0.000008) + mesh))
    with pytest.raises(PreflightError, match="housing"):
        check_urdf(_robot(tmp_path, _inertial(1000) + mesh))


@pytest.mark.parametrize("target", _TARGETS)
def test_model_reports_all_unit_and_preflight_errors_before_output(tmp_path, capsys, target):
    trimesh.creation.box(extents=(100, 1, 1)).export(tmp_path / "rail.stl")
    urdf = _robot(tmp_path, _inertial(15000) + _mesh("rail.stl", kind="collision")
                  + _mesh("missing.obj"))
    out = tmp_path / "out"
    assert main(["model", str(urdf), "--target", target, "-o", str(out)]) == 1
    result = capsys.readouterr()
    assert "missing.obj" in result.err
    assert "rail.stl" in result.err
    assert any("housing" in line and "mass" in line.lower() for line in result.err.splitlines())
    assert result.out == ""
    assert not out.exists()


@pytest.mark.parametrize("target", _TARGETS)
def test_skip_unit_check_converts_and_reports_override(tmp_path, capsys, target):
    trimesh.creation.box(extents=(100, 1, 1)).export(tmp_path / "rail.stl")
    urdf = _robot(tmp_path, _inertial(15000) + _mesh("package://parts/rail.stl", kind="collision"))
    out = tmp_path / "out"
    rc = main(["model", str(urdf), "--target", target, "-o", str(out),
               "--package", f"parts={tmp_path}", "--skip-unit-check"])
    result = capsys.readouterr()
    assert rc == 0, result.err
    assert "--skip-unit-check" in result.err
    product = Path(result.out.splitlines()[-1])
    assert product.is_relative_to(out) and product.is_file()
    report = json.loads((out / "conversion_report.json").read_bytes())
    assert report["target"] == target
    assert report["skipped_checks"] == ["unit"]


@pytest.mark.parametrize("target", _TARGETS)
def test_reconversion_without_override_clears_skipped_check(tmp_path, capsys, target):
    box = '<collision><geometry><box size="1 1 1"/></geometry></collision>'
    urdf = _robot(tmp_path, _inertial(1) + box)
    out = tmp_path / "out"
    args = ["model", str(urdf), "--target", target, "-o", str(out)]
    report = out / "conversion_report.json"
    assert main([*args, "--skip-unit-check"]) == 0, capsys.readouterr().err
    assert json.loads(report.read_bytes())["skipped_checks"] == ["unit"]

    assert main(args) == 0, capsys.readouterr().err
    if report.exists():
        assert "skipped_checks" not in json.loads(report.read_bytes())


@pytest.mark.parametrize("target", _TARGETS)
def test_skip_report_cannot_overwrite_input(tmp_path, capsys, target):
    urdf = tmp_path / "conversion_report.json"
    _robot(tmp_path, _inertial(1)).rename(urdf)
    original = urdf.read_bytes()
    assert main(["model", str(urdf), "--target", target, "-o", str(tmp_path),
                 "--skip-unit-check"]) == 1
    assert "output would overwrite input URDF" in capsys.readouterr().err
    assert urdf.read_bytes() == original


def test_skip_unit_check_preserves_missing_mesh_error(tmp_path, capsys):
    urdf = _robot(tmp_path, _inertial(15000) + _mesh("missing.stl"))
    out = tmp_path / "out"
    rc = main(["model", str(urdf), "--target", "isaac", "-o", str(out), "--skip-unit-check"])
    err = capsys.readouterr().err
    assert rc == 1, err
    assert "mesh file not found" in err and "missing.stl" in err
    assert "15000" not in err
    assert not out.exists()
