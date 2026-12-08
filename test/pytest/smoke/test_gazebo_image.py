"""Gazebo test image dependencies and smoke test behavior."""

import os
from pathlib import Path
import subprocess
import sys


def test_software_rendering_packages_are_explicitly_installed():
    # Gazebo dependencies can pull these in even if the image omits them.
    # APT marks packages requested explicitly as manual.
    result = subprocess.run(
        ["apt-mark", "showmanual"], check=True, capture_output=True, text=True
    )
    assert {"libgl1-mesa-dri", "libegl1"} <= set(result.stdout.splitlines())


def test_version_checks_skip_when_gz_is_missing(tmp_path):
    smoke_test = Path(__file__).with_name("test_gz_versions.py")
    result = subprocess.run(
        [
            sys.executable, "-m", "pytest", "-q", "-p", "no:cacheprovider",
            f"{smoke_test}::test_gz_reports_version",
        ],
        env={**os.environ, "PATH": str(tmp_path)},
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
        timeout=30,
    )
    assert result.returncode == 0, result.stdout
    assert "2 skipped" in result.stdout, result.stdout
