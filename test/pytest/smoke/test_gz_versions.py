"""The Docker test image provides the Gazebo SDF and simulator commands."""

import re
import shutil
import subprocess

import pytest


@pytest.mark.skipif(shutil.which("gz") is None, reason="gz is missing from PATH")
@pytest.mark.parametrize(
    ("command", "version_flag"),
    [("sdf", "--versions"), ("sim", "--version")],
    ids=["sdf", "sim"],
)
def test_gz_reports_version(command, version_flag):
    result = subprocess.run(
        ["gz", command, version_flag],
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
        timeout=30,
    )
    assert result.returncode == 0, result.stdout
    assert re.search(r"\b\d+\.\d+\b", result.stdout), result.stdout
