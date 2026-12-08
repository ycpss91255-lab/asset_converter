import subprocess
import sys
from pathlib import Path

import pytest


def _model(*args):
    # Other pytest modules import USD during collection. Start with a clean
    # module cache so an already imported Isaac backend cannot mask a dependency.
    code = (
        "import sys\n"
        "sys.modules['pxr'] = sys.modules['urdf_usd_converter'] = None\n"
        "from asset_converter.cli import main\n"
        "sys.exit(main())"
    )
    return subprocess.run(
        [sys.executable, "-c", code, "model", *args], capture_output=True, text=True,
    )


@pytest.fixture
def gazebo_model(tmp_path, monkeypatch):
    gz = tmp_path / "gz"
    sdf = '<sdf version="1.9"><model name="r"><link name="base"/></model></sdf>'
    gz.write_text(f"#!/bin/sh\nprintf '%s\\n' '{sdf}'\n")
    gz.chmod(0o755)
    monkeypatch.setenv("PATH", str(tmp_path))
    urdf = tmp_path / "r.urdf"
    urdf.write_text('<robot name="r"><link name="base"/></robot>')
    return urdf


def test_model_help_advertises_gazebo_without_isaac_dependencies():
    result = _model("--help")
    assert result.returncode == 0, result.stderr
    assert "gazebo" in result.stdout
    assert "not implemented" not in " ".join(result.stdout.lower().split())


def test_gazebo_dispatch_without_isaac_dependencies(gazebo_model, tmp_path):
    dest = tmp_path / "models"
    out = dest / "r"
    out.mkdir(parents=True)
    previous = out / "previous.txt"
    previous.write_text("previous conversion")

    result = _model(gazebo_model, "--target", "gazebo", "-o", out)

    # The backend may report a conversion failure until #148 adds SDF output.
    if result.returncode == 0:
        product = Path(result.stdout.strip())
        assert product.resolve().is_relative_to(out)
        assert product.is_file() and product != previous
    else:
        assert result.returncode == 1, result.stderr
        assert "not implemented" in result.stderr.lower()
        assert len(result.stderr.splitlines()) == 1
        assert not result.stdout
        assert list(out.iterdir()) == [previous]
    assert previous.read_text() == "previous conversion"
    assert list(dest.iterdir()) == [out]


def test_gazebo_preflight_uses_package_map(gazebo_model, tmp_path):
    uri = "package://parts/missing.stl"
    gazebo_model.write_text(
        '<robot name="r"><link name="base"><visual><geometry>'
        f'<mesh filename="{uri}"/></geometry></visual></link></robot>'
    )
    out = tmp_path / "out"
    result = _model(gazebo_model, "--target", "gazebo", "-o", out,
                    "--package", f"parts={tmp_path}")
    assert result.returncode == 1, result.stderr
    assert f"mesh file not found: {uri}" in result.stderr
    assert not out.exists()


@pytest.mark.parametrize(("config", "entry", "diagnostic"), [
    ("actuation", '[[joint]]\njoint = "ghost"\nmode = "velocity"\nkv_Nms_rad = 1',
     "no joint 'ghost' in the URDF"),
    ("sensors", '[[sensor]]\nname = "i"\ntype = "imu"\nlink = "ghost"\nupdate_rate_hz = 10',
     "'ghost' is not a link of the URDF"),
    ("contact", '[[link]]\nlink = "base"\nfriction = -1', "link[0].friction"),
], ids=["actuation", "sensors", "contact"])
def test_gazebo_validates_toml_without_isaac_dependencies(
    gazebo_model, tmp_path, config, entry, diagnostic,
):
    toml = tmp_path / f"{config}.toml"
    toml.write_text(f'schema_version = "1.0"\n{entry}\n')
    out = tmp_path / "out"
    result = _model(gazebo_model, "--target", "gazebo", "-o", out, f"--{config}", toml)
    assert result.returncode == 1, result.stderr
    assert toml.name in result.stderr
    assert diagnostic in result.stderr
    assert "Traceback" not in result.stderr
    assert not out.exists()
