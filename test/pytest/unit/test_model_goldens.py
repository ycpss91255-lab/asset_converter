"""Characterize the complete output of the public model command."""

import subprocess
import sys
from pathlib import Path

import pytest


@pytest.mark.parametrize(("target", "product"), [
    ("isaac", "arm.usda"),
    ("gazebo", "arm/model.sdf"),
    ("mujoco", "arm.xml"),
])
def test_model_output_matches_golden(target, product, tmp_path, assert_golden_tree):
    fixtures = Path(__file__).resolve().parents[1] / "fixtures" / "gazebo"
    out = tmp_path / "out"
    result = subprocess.run(
        [sys.executable, "-m", "asset_converter", "model", fixtures / "arm.urdf",
         "--target", target, "--actuation", fixtures / "actuation.toml", "-o", out],
        capture_output=True, text=True,
    )
    assert result.returncode == 0, result.stderr
    assert result.stdout.splitlines()[-1] == str(out / product)
    assert_golden_tree(f"model-{target}", out)
