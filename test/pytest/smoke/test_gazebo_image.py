"""Gazebo test image dependencies and smoke test behavior."""

import subprocess


def test_software_rendering_packages_are_explicitly_installed():
    # Gazebo dependencies can pull these in even if the image omits them.
    # APT marks packages requested explicitly as manual.
    result = subprocess.run(
        ["apt-mark", "showmanual"], check=True, capture_output=True, text=True
    )
    assert {"libgl1-mesa-dri", "libegl1"} <= set(result.stdout.splitlines())
