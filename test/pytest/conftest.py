import shutil
from pathlib import Path

import mujoco
import pytest


@pytest.fixture
def gazebo_model(tmp_path):
    fixture = Path(__file__).parent / "fixtures" / "gazebo" / "arm.urdf"
    urdf = tmp_path / fixture.name
    shutil.copyfile(fixture, urdf)
    return urdf


@pytest.fixture
def load_mjcf():
    def load(path):
        return mujoco.MjModel.from_xml_path(str(path))

    return load


@pytest.fixture
def count():
    def count_objects(model, kind):
        return {
            "joint": model.njnt,
            "actuator": model.nu,
            "sensor": model.nsensor,
            "camera": model.ncam,
        }[kind]

    return count_objects
