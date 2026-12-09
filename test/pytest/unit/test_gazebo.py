import re
import shutil
import subprocess
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

from asset_converter.convert import ConvertError, convert_model


pytestmark = pytest.mark.skipif(shutil.which("gz") is None, reason="gz is missing from PATH")


def test_model_package_uses_parser_version(gazebo_model, tmp_path):
    official = subprocess.run(
        ["gz", "sdf", "-p", gazebo_model], capture_output=True, check=True, timeout=30,
    )
    version = ET.fromstring(official.stdout).attrib["version"]

    out = tmp_path / "models"
    product = convert_model("gazebo", gazebo_model, out)

    assert product == out / "arm" / "model.sdf"
    assert list(out.rglob("*.sdf")) == [product]
    assert not list(out.rglob("*.world"))
    assert (product.parent / "meshes").is_dir()
    config = ET.parse(product.with_name("model.config")).getroot()
    assert config.tag == "model"
    assert config.findtext("name") == "arm"
    assert config.findtext(f"sdf[@version='{version}']") == "model.sdf"

    root = ET.parse(product).getroot()
    assert root.tag == "sdf" and root.attrib["version"] == version
    assert root.find("world") is None
    model, = root.findall("model")
    assert model.attrib["name"] == config.findtext("name")
    checked = subprocess.run(
        ["gz", "sdf", "-k", product], capture_output=True, text=True, timeout=30,
    )
    assert checked.returncode == 0 and "Valid." in checked.stdout, checked
    assert not re.search(r"error|warning", checked.stderr, re.I), checked.stderr


def test_sdf_preserves_urdf_physics(gazebo_model, tmp_path):
    original = gazebo_model.read_bytes()
    urdf = ET.fromstring(original)
    product = convert_model("gazebo", gazebo_model, tmp_path / "out")
    assert gazebo_model.read_bytes() == original
    model = ET.parse(product).find("model")
    assert model.attrib["name"] == urdf.attrib["name"]
    for tag in ("link", "joint"):
        assert sorted(e.attrib["name"] for e in model.findall(tag)) == sorted(
            e.attrib["name"] for e in urdf.findall(tag)
        )
    for link in urdf.findall("link"):
        actual = model.find(f"link[@name='{link.attrib['name']}']")
        assert len(actual.findall("collision")) == len(link.findall("collision"))
        assert float(actual.findtext("inertial/mass")) == pytest.approx(
            float(link.find("inertial/mass").attrib["value"])
        )
        for component, value in link.find("inertial/inertia").attrib.items():
            tensor_value = float(actual.findtext(f"inertial/inertia/{component}"))
            assert tensor_value == pytest.approx(float(value))

    for joint in urdf.findall("joint"):
        actual = model.find(f"joint[@name='{joint.attrib['name']}']")
        assert actual.attrib["type"] == joint.attrib["type"]
        for endpoint in ("parent", "child"):
            assert actual.findtext(endpoint) == joint.find(endpoint).attrib["link"]
    axis = model.find("joint[@name='elbow']/axis")
    assert [float(n) for n in axis.findtext("xyz").split()] == [0, 1, 0]
    for tag in ("limit", "dynamics"):
        for field, value in urdf.find(f"joint[@name='elbow']/{tag}").attrib.items():
            assert float(axis.findtext(f"{tag}/{field}")) == pytest.approx(float(value))


@pytest.mark.parametrize(("ixx", "effort"), [(0.075, 12), (0.08, 17.25)],
                         ids=["edited-inertia", "edited-effort"])
def test_sdf_tracks_urdf_inertia_and_effort(gazebo_model, tmp_path, ixx, effort):
    tree = ET.parse(gazebo_model)
    tree.find("link[@name='forearm']/inertial/inertia").set("ixx", str(ixx))
    tree.find("joint[@name='elbow']/limit").set("effort", str(effort))
    tree.write(gazebo_model)

    # With a sensor, Gazebo imports the parsed URDF tree prepared for sensor mounts.
    imu = Path(__file__).resolve().parents[1] / "fixtures" / "gazebo" / "imu.toml"
    product = convert_model("gazebo", gazebo_model, tmp_path / "out", sensors=imu)
    model = ET.parse(product).find("model")
    assert float(model.findtext("link[@name='forearm']/inertial/inertia/ixx")) == pytest.approx(ixx)
    assert float(model.findtext("joint[@name='elbow']/axis/limit/effort")) == pytest.approx(effort)


@pytest.mark.parametrize("defect", ["missing-inertial", "unknown-child"])
def test_bad_urdf_preserves_previous_model(gazebo_model, tmp_path, defect):
    tree = ET.parse(gazebo_model)
    if defect == "missing-inertial":
        mount = tree.find("link[@name='mount']")
        mount.remove(mount.find("inertial"))
        diagnostic = r"\bmount\b.*<inertial>"
    else:
        tree.find("joint[@name='elbow']/child").set("link", "unknown_child")
        diagnostic = r"\bunknown_child\b"
    tree.write(gazebo_model)

    out = tmp_path / "models"
    previous = out / "arm" / "model.sdf"
    previous.parent.mkdir(parents=True)
    previous.write_text("previous model")
    with pytest.raises(ConvertError, match=diagnostic) as exc:
        convert_model("gazebo", gazebo_model, out)
    assert len(str(exc.value).splitlines()) == 1
    assert previous.read_text() == "previous model"
    assert set(out.rglob("*")) == {previous.parent, previous}
    assert set(tmp_path.iterdir()) == {gazebo_model, out}


@pytest.mark.parametrize(("stdout", "stderr", "status", "diagnostic"), [
    pytest.param(None, "\x1b[1;31mError [parser_urdf.cc:42]\x1b[0m invalid axis", 0,
                 "invalid axis", id="error"),
    pytest.param(None, "\x1b[33mWarning\x1b[0m: ignored joint data", 0,
                 "ignored joint data", id="warning"),
    pytest.param(None, "", 1, "exit code 1", id="nonzero"),
    pytest.param("", "", 0, "invalid XML", id="empty"),
    pytest.param("<sdf", "", 0, "invalid XML", id="malformed"),
    pytest.param("<robot version='1.11'><model name='a'><link name='b'/></model></robot>",
                 "", 0, "versioned <sdf> root", id="wrong-root"),
    pytest.param("<sdf version='1.11'/>", "", 0, "single model", id="no-model"),
    pytest.param("<sdf version='1.11'><model name='a'/></sdf>", "", 0, "at least one link", id="no-link"),
    pytest.param("<sdf version='1.11'><model name='a'><link name='a'/></model>"
                 "<model name='b'><link name='b'/></model></sdf>", "", 0, "single model", id="two-models"),
])
def test_parser_failure_leaves_no_output(
    gazebo_model, tmp_path, monkeypatch, stdout, stderr, status, diagnostic,
):
    # Keep stdout valid when isolating the status and stderr checks.
    if stdout is None:
        stdout = subprocess.run(
            ["gz", "sdf", "-p", gazebo_model], check=True, capture_output=True, text=True, timeout=30,
        ).stdout
    invocation = tmp_path / "parser-input"
    gz = tmp_path / "gz"
    gz.write_text(
        f"#!{sys.executable}\n"
        "import sys\n"
        "from pathlib import Path\n"
        "if sys.argv[1:3] == ['sdf', '-p']:\n"
        f"    Path({str(invocation)!r}).write_text(str(Path(sys.argv[-1]).resolve()))\n"
        f"    sys.stdout.write({stdout!r})\n"
        f"    sys.stderr.write({stderr!r})\n"
        f"    sys.exit({status})\n"
        "print('Valid.')\n"
    )
    gz.chmod(0o755)
    monkeypatch.setenv("PATH", str(tmp_path))
    out = tmp_path / "models"
    with pytest.raises(ConvertError, match=diagnostic) as exc:
        convert_model("gazebo", gazebo_model, out)
    assert invocation.is_file(), "expected gz sdf -p to process the URDF"
    assert invocation.read_text() != str(gazebo_model.resolve())
    message = str(exc.value)
    assert len(message.splitlines()) == 1 and "\x1b" not in message
    assert not out.exists()
    assert set(tmp_path.iterdir()) == {gazebo_model, gz, invocation}


@pytest.mark.parametrize(("status", "stdout", "stderr", "diagnostic"), [
    pytest.param(7, b"Valid.\n", b"", r"gz sdf -k.*exit code 7", id="nonzero"),
    pytest.param(0, b"Valid.\n", b"Warning: unknown element <servo_gain>\n",
                 r"gz sdf -k.*<servo_gain>", id="warning"),
    pytest.param(0, b"", b"", r"gz sdf -k.*model\.sdf", id="missing-valid"),
    pytest.param(0, b"Not Valid.\n", b"", r"gz sdf -k.*model\.sdf", id="partial-valid"),
])
def test_validator_failure_preserves_previous_model(
    gazebo_model, tmp_path, monkeypatch, status, stdout, stderr, diagnostic,
):
    run = subprocess.run

    def fail_validation(args, **kwargs):
        if args[:3] == ["gz", "sdf", "-k"]:
            assert args[3].name == "model.sdf" and args[3].is_file()
            return subprocess.CompletedProcess(args, status, stdout, stderr)
        return run(args, **kwargs)

    monkeypatch.setattr(subprocess, "run", fail_validation)
    out = tmp_path / "models"
    previous = out / "arm" / "model.sdf"
    previous.parent.mkdir(parents=True)
    previous.write_text("previous model")
    with pytest.raises(ConvertError, match=diagnostic):
        convert_model("gazebo", gazebo_model, out)
    assert previous.read_text() == "previous model"
    assert set(out.rglob("*")) == {previous.parent, previous}
