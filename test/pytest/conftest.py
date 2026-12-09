import hashlib
import json
import os
import shutil
import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path

import mujoco
import pytest


@pytest.fixture
def output_bytes():
    def snapshot(directory):
        return {p.relative_to(directory): p.read_bytes()
                for p in directory.rglob("*") if p.is_file()}

    return snapshot


@pytest.fixture
def assert_golden_tree():
    fixtures = Path(__file__).parent / "fixtures"

    def compare(case, output, *, mount=None):
        native_version = None
        if case == "model-gazebo":
            # The captured baseline is Harmonic. Check the native version before
            # mapping just the two version tags to their captured bytes.
            native = subprocess.check_output(["gz", "sdf", "-p", fixtures / "gazebo/arm.urdf"])
            native_version = ET.fromstring(native).attrib["version"].encode("ascii")
            case = "model-gazebo-1.11"
        actual = {}
        for path in sorted(output.rglob("*")):
            name = path.relative_to(output).as_posix()
            if path.is_dir():
                actual[name + "/"] = None  # Include empty directories such as arm/meshes.
                continue
            data = path.read_bytes()
            if native_version is not None and name in {"arm/model.sdf", "arm/model.config"}:
                tag = b'<sdf version="' + native_version + b'">'
                assert data.count(tag) == 1
                data = data.replace(tag, b'<sdf version="1.11">')
            if mount is not None and name == "scene.sdf":
                # The three include URIs contain this test's absolute mount.
                prefix = b"<uri>" + os.fsencode(mount) + b"/"
                assert data.count(prefix) == 3
                data = data.replace(prefix, b"<uri>{ASSET_ROOT}/")
            actual[name] = hashlib.sha256(data).hexdigest()
        assert actual, f"empty output for {case}"
        golden = fixtures / "backend_goldens" / f"{case}.json"
        assert golden.is_file(), f"Missing golden {case}: {json.dumps(actual)}"
        assert actual == json.loads(golden.read_text())

    return compare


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
