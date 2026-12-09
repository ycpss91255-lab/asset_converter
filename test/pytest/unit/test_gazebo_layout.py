import os
import shutil
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

from asset_converter.backends.gazebo import model as gazebo
from asset_converter.convert import ConvertError, convert_model


pytestmark = pytest.mark.skipif(shutil.which("gz") is None, reason="gz is missing from PATH")
MESH_URDF = Path(__file__).resolve().parents[1] / "fixtures" / "simready" / "gate_arm.urdf"


def _snapshot(directory):
    return {
        path.relative_to(directory): path.read_bytes() if path.is_file() else None
        for path in directory.rglob("*")
    }


def test_republish_replaces_model_files_and_keeps_other_files(tmp_path):
    out = tmp_path / "models"
    product = convert_model("gazebo", MESH_URDF, out)
    assert product == out / "gate_arm" / "model.sdf"
    config = product.with_name("model.config")
    uri = ET.parse(product).findtext(".//visual/geometry/mesh/uri")
    mesh = product.parent / uri
    assert mesh.is_relative_to(product.parent / "meshes") and mesh.is_file()

    for path in (product, config, mesh):
        path.write_bytes(b"previous contents")
    notes = (out / "notes", product.parent / "notes", mesh.parent / "notes")
    for path in notes:
        path.write_bytes(b"user file")

    assert convert_model("gazebo", MESH_URDF, out) == product
    metadata = ET.parse(config)
    assert metadata.findtext("name") == "gate_arm"
    assert metadata.findtext("sdf") == product.name
    assert ET.parse(product).findtext(".//visual/geometry/mesh/uri") == uri
    assert mesh.read_bytes() == MESH_URDF.with_name("base_visual.obj").read_bytes()
    for path in notes:
        assert path.read_bytes() == b"user file"


def test_republish_creates_no_backup_directories_in_output(gazebo_model, tmp_path, monkeypatch):
    out = tmp_path / "models"
    product = convert_model("gazebo", gazebo_model, out)
    product.write_bytes(b"previous sdf")
    # Observe the user-visible tree during replacement. The publisher cleans
    # up on success, so a comparison after it returns would miss the backups.
    mkdir = os.mkdir
    created = []

    def observe_mkdir(path, *args, **kwargs):
        result = mkdir(path, *args, **kwargs)
        if Path(path).is_relative_to(out):
            created.append(Path(path).relative_to(out))
        return result

    monkeypatch.setattr(os, "mkdir", observe_mkdir)
    assert convert_model("gazebo", gazebo_model, out) == product
    assert ET.parse(product).find("model").get("name") == "arm"
    assert created == []


@pytest.mark.parametrize("existing", [False, True], ids=["new", "existing"])
@pytest.mark.parametrize("operation", [
    pytest.param("bundle_meshes", id="mesh-bundling"),
    pytest.param("write_sensors", id="sensors"),
    pytest.param("_child", id="friction"),
    pytest.param("_gz_sdf", id="sdf-validation"),
])
def test_postprocess_failure_preserves_output(tmp_path, monkeypatch, existing, operation):
    sensors = tmp_path / "sensors.toml"
    sensors.write_text(
        'schema_version = "1.0"\n[[sensor]]\nname = "imu"\ntype = "imu"\n'
        'link = "base"\nupdate_rate_hz = 100\n'
    )
    out = tmp_path / "models"
    if existing:
        model = out / "gate_arm"
        (model / "meshes").mkdir(parents=True)
        (model / "model.sdf").write_bytes(b"previous sdf")
        (model / "model.config").write_bytes(b"previous config")
        (model / "meshes" / "custom.obj").write_bytes(b"user mesh")
    before = _snapshot(tmp_path)
    original = getattr(gazebo, operation)

    def fail_after_step(*args):
        result = original(*args)
        if operation == "_gz_sdf" and args[0] != "-k":
            return result
        if operation == "_child" and args[1] != "friction":
            return result
        raise ConvertError(f"injected failure in {operation}")

    monkeypatch.setattr(gazebo, operation, fail_after_step)
    with pytest.raises(ConvertError, match=f"injected failure in {operation}"):
        convert_model("gazebo", MESH_URDF, out, sensors=sensors)
    assert _snapshot(tmp_path) == before


def test_publish_conflict_preserves_existing_model(gazebo_model, tmp_path):
    out = tmp_path / "models"
    model = out / "arm"
    # The destination is an occupied directory. Moving the new model.sdf
    # into it would also collide with an existing file inside.
    conflict = model / "model.sdf"
    conflict.mkdir(parents=True)
    (conflict / "model.sdf").write_bytes(b"user file")
    (model / "model.config").write_bytes(b"previous config")
    before = _snapshot(out)

    with pytest.raises((OSError, ConvertError), match=r"model\.sdf"):
        convert_model("gazebo", gazebo_model, out)
    assert _snapshot(out) == before

    # Move the user's directory aside and retry the same publication.
    conflict.rename(model / "saved")
    product = convert_model("gazebo", gazebo_model, out)
    assert product == model / "model.sdf"
    assert ET.parse(product).find("model").get("name") == "arm"
    assert (model / "saved" / "model.sdf").read_bytes() == b"user file"


def test_interrupted_republish_restores_existing_model(gazebo_model, tmp_path, monkeypatch):
    out = tmp_path / "models"
    model = out / "arm"
    model.mkdir(parents=True)
    product = model / "model.sdf"
    product.write_bytes(b"previous sdf")
    (model / "model.config").write_bytes(b"previous config")
    before = _snapshot(out)
    replace = Path.replace

    # Interrupt after the rename takes effect, before the publisher resumes.
    with monkeypatch.context() as patch:
        def interrupt_after_replace(src, dst):
            result = replace(src, dst)
            if dst == product:
                patch.undo()
                raise KeyboardInterrupt
            return result

        patch.setattr(Path, "replace", interrupt_after_replace)
        with pytest.raises(KeyboardInterrupt):
            convert_model("gazebo", gazebo_model, out)
    assert _snapshot(out) == before
