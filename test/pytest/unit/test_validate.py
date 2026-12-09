"""Round-trip validation through the public CLI and registered model writers."""

import json
import re
import subprocess
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

from asset_converter.backends import get_backend
from asset_converter.cli import main


FIXTURES = Path(__file__).resolve().parents[1] / "fixtures"
TARGETS = {"isaac", "gazebo", "mujoco"}


def _checks(report, target):
    return report["targets"][target]["checks"]


@pytest.mark.parametrize("fixture", ["arm", "tilt_tray"])
def test_validate_reference_models_on_all_targets(fixture, tmp_path):
    if fixture == "arm":
        source = FIXTURES / "gazebo/arm.urdf"
        options = ["--target", "all", "--sensors", source.with_name("imu.toml")]
        body, joint = "forearm", "elbow"
    else:
        source = FIXTURES / "tilt_tray/portable.urdf.xacro"
        options = ["--package", "test_meshes=..", "--contact", source.with_name("contact.toml")]
        body, joint = "tray", "tilt"

    result = subprocess.run(
        [sys.executable, "-m", "asset_converter", "validate", source, *options,
         "--actuation", source.with_name("actuation.toml")],
        cwd=tmp_path, capture_output=True, text=True,
    )
    assert result.returncode == 0, (result.stdout, result.stderr)
    report = json.loads(result.stdout)
    assert set(report["targets"]) == TARGETS
    for target in TARGETS:
        checks = _checks(report, target)
        assert all(check["ok"] is True for check in checks)
        assert {"link_count", "joint_count"} <= {check["field"] for check in checks}
        named = {(check["field"], check.get("name")) for check in checks}
        assert {("joint_type", joint), ("mass", body), ("inertia_eigenvalues", body)} <= named
        assert target in result.stderr.lower()
    assert re.search(r"\b(pass(?:ed)?|ok|success(?:ful)?|matched)\b|通過", result.stderr, re.I)
    assert not list(tmp_path.iterdir())


@pytest.mark.parametrize(("source", "options", "diagnostic"), [
    ("gazebo/arm.urdf", ["--sensors", str(FIXTURES / "gazebo/sensors.toml")], "3d_lidar"),
    ("tilt_tray/tilt_tray.urdf.xacro", ["--package", "test_meshes=.."], "red_cube.dae"),
])
def test_validate_reports_unsupported_mujoco_inputs(capsys, source, options, diagnostic):
    rc = main(["validate", str(FIXTURES / source), "--target", "mujoco", *options])
    assert rc == 1
    report = json.loads(capsys.readouterr().out)
    assert diagnostic in report["targets"]["mujoco"]["error"]


def _edit_product(monkeypatch, target, edit):
    """Change the real on-disk product after the backend has validated and published it."""
    backend = type(get_backend(target))
    publish = backend.publish_model
    outputs = []

    def publish_then_edit(self, stage, out, product, report):
        publish(self, stage, out, product, report)
        if self.name == target:
            outputs.append(out)
            edit(out / product)

    monkeypatch.setattr(backend, "publish_model", publish_then_edit)
    return outputs


def _validate(source, target, capsys, expected_exit):
    rc = main(["validate", str(source), "--target", target])
    result = capsys.readouterr()
    assert rc == expected_exit, (result.out, result.err)
    report = json.loads(result.out)
    assert set(report["targets"]) == (TARGETS if target == "all" else {target})
    return report


@pytest.mark.parametrize(("field", "name"), [
    ("link_count", None),
    ("joint_count", None),
    ("joint_type", "elbow"),
    ("inertia_eigenvalues", "base"),
])
def test_validate_identifies_changed_sdf_check(gazebo_model, monkeypatch, capsys, field, name):
    def edit(path):
        tree = ET.parse(path)
        model = tree.find("model")
        if field == "link_count":
            ET.SubElement(model, "link", name="unexpected")
        elif field == "joint_count":
            model.remove(model.find("joint[@name='mount_joint']"))
            # Keep the detached link's pose valid so this isolates the count.
            pose = model.find("link[@name='mount']/pose[@relative_to='mount_joint']")
            if pose is not None:
                pose.set("relative_to", "forearm")
                pose.text = "0 0 0.2 0 0 0"
        elif field == "joint_type":
            model.find("joint[@name='elbow']").set("type", "prismatic")
        else:
            # Same diagonal and trace, different principal moments.
            model.find("link[@name='base']/inertial/inertia/ixy").text = "0.05"
        tree.write(path)

    _edit_product(monkeypatch, "gazebo", edit)
    checks = _checks(_validate(gazebo_model, "gazebo", capsys, 1), "gazebo")
    assert any(check["ok"] is False and check["field"] == field
               and (name is None or check["name"] == name) for check in checks)


@pytest.mark.parametrize("target", sorted(TARGETS))
def test_validate_detects_redistributed_link_mass(target, gazebo_model, monkeypatch, capsys):
    # Keep the total mass unchanged so a whole-robot mass check cannot pass.
    masses = {"base": 3.25, "forearm": 1.5}

    def edit(path):
        if target == "isaac":
            from pxr import Usd, UsdPhysics

            stage = Usd.Stage.Open(str(path))
            for name, mass in masses.items():
                body, = [p for p in stage.Traverse() if p.GetName() == name
                         and p.HasAPI(UsdPhysics.RigidBodyAPI)]
                UsdPhysics.MassAPI(body).GetMassAttr().Set(mass)
            stage.GetRootLayer().Save()
        else:
            tree = ET.parse(path)
            for name, mass in masses.items():
                if target == "gazebo":
                    tree.find(f"model/link[@name='{name}']/inertial/mass").text = str(mass)
                else:
                    tree.find(f".//body[@name='{name}']/inertial").set("mass", str(mass))
            tree.write(path)

    monkeypatch.chdir(gazebo_model.parent)
    outputs = _edit_product(monkeypatch, target, edit)
    selection = "all" if target == "gazebo" else target
    report = _validate(gazebo_model, selection, capsys, 1)
    for other in set(report["targets"]) - {target}:
        checks = _checks(report, other)
        assert checks and all(check["ok"] is True for check in checks)
    failures = {c["name"]: c["actual"] for c in _checks(report, target)
                if c["field"] == "mass" and c["ok"] is False}
    assert failures == masses
    assert outputs
    assert all(not out.exists() and not out.is_relative_to(gazebo_model.parent) for out in outputs)
    assert set(gazebo_model.parent.iterdir()) == {gazebo_model}


@pytest.mark.parametrize(("relative_change", "exit_code"), [(5e-7, 0), (2e-6, 1)])
def test_validate_inertia_uses_relative_tolerance(
    gazebo_model, monkeypatch, capsys, relative_change, exit_code,
):
    def edit(path):
        tree = ET.parse(path)
        ixx = tree.find("model/link[@name='forearm']/inertial/inertia/ixx")
        ixx.text = str(float(ixx.text) * (1 + relative_change))
        tree.write(path)

    _edit_product(monkeypatch, "gazebo", edit)
    checks = _checks(_validate(gazebo_model, "gazebo", capsys, exit_code), "gazebo")
    inertia, = [c for c in checks if c["field"] == "inertia_eigenvalues" and c["name"] == "forearm"]
    assert inertia["ok"] is (exit_code == 0)


def test_validate_accounts_for_reduced_fixed_joint(gazebo_model, capsys):
    tree = ET.parse(gazebo_model)
    robot = tree.getroot()
    robot.remove(robot.find("gazebo[@reference='mount_joint']"))
    # Rotate the mount's anisotropic inertia by 90 degrees about Z. Its
    # centre of mass is already 0.2 m from the forearm's along Z.
    robot.find("joint[@name='mount_joint']/origin").set("rpy", "0 0 1.5707963267948966")
    tensor = robot.find("link[@name='mount']/inertial/inertia")
    tensor.attrib.update(iyy="0.014", izz="0.017")
    tree.write(gazebo_model)

    checks = _checks(_validate(gazebo_model, "gazebo", capsys, 0), "gazebo")
    values = {c["field"]: c["actual"] for c in checks if c.get("name") == "forearm"}
    assert values["mass"] == pytest.approx(1.5)
    shift = (1.25 * 0.25 / 1.5) * 0.2**2
    moments = [0.08 + 0.014 + shift, 0.09 + 0.01 + shift, 0.1 + 0.017]
    assert sorted(values["inertia_eigenvalues"]) == pytest.approx(moments, rel=1e-6)


@pytest.mark.parametrize("option", ["--actuation", "--sensors", "--contact"])
def test_validate_reads_requested_sidecar(gazebo_model, capsys, option):
    missing = gazebo_model.with_name("absent.toml")
    rc = main(["validate", str(gazebo_model), "--target", "gazebo", option, str(missing)])
    result = capsys.readouterr()
    assert rc == 1, result.err
    assert missing.name in result.out + result.err


@pytest.mark.parametrize("target", ["gazebo", "mujoco"])
def test_validate_repeated_models_are_byte_identical(target, gazebo_model, monkeypatch, capsys,
                                                     output_bytes):
    snapshots = []

    def record(product):
        directory = product.parents[1] if target == "gazebo" else product.parent
        snapshots.append(output_bytes(directory))

    outputs = _edit_product(monkeypatch, target, record)
    for _ in range(2):
        _validate(gazebo_model, target, capsys, 0)
    assert len(snapshots) >= 2 and snapshots[0]
    assert all(snapshot == snapshots[0] for snapshot in snapshots[1:])
    assert all(not out.exists() for out in outputs)


@pytest.mark.parametrize("target", ["gazebo", "mujoco"])
def test_validate_rejects_unresolvable_native_reference(target, gazebo_model, monkeypatch, capsys):
    def edit(path):
        tree = ET.parse(path)
        if target == "gazebo":
            link = tree.find("model/link[@name='forearm']")
            pose = link.find("pose")
            if pose is None:
                pose = ET.SubElement(link, "pose")
                pose.text = "0 0 0 0 0 0"
            pose.set("relative_to", "missing_frame")
        else:
            tree.find(".//geom").set("material", "missing_material")
        tree.write(path)

    # The XML and all five requested quantities still look valid to a tag reader.
    outputs = _edit_product(monkeypatch, target, edit)
    rc = main(["validate", str(gazebo_model), "--target", target])
    result = capsys.readouterr()
    assert rc == 1, (result.out, result.err)
    assert outputs and "missing_" in result.out + result.err


def test_validate_accepts_equivalent_inertia_eigenvalues(gazebo_model, monkeypatch, capsys):
    def rotate_tensor(path):
        tree = ET.parse(path)
        tensor = tree.find("model/link[@name='forearm']/inertial/inertia")
        # A 45-degree rotation about Z preserves the three principal moments.
        tensor.find("ixx").text = tensor.find("iyy").text = "0.085"
        tensor.find("ixy").text = "0.005"
        tree.write(path)

    _edit_product(monkeypatch, "gazebo", rotate_tensor)
    checks = _checks(_validate(gazebo_model, "gazebo", capsys, 0), "gazebo")
    inertia, = [c for c in checks if c["field"] == "inertia_eigenvalues" and c["name"] == "forearm"]
    assert sorted(inertia["actual"]) == pytest.approx([0.08, 0.09, 0.10], rel=1e-6)
