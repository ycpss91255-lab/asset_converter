import shutil
import subprocess
import xml.etree.ElementTree as ET

import pytest

from asset_converter.convert import convert_model


pytestmark = pytest.mark.skipif(shutil.which("gz") is None, reason="gz is missing from PATH")


@pytest.mark.parametrize("root_link", [
    pytest.param(None, id="floating"),
    pytest.param("base_footprint", id="floating-footprint"),
    pytest.param("world", id="world-fixed"),
])
def test_sdf_base_attachment(gazebo_model, tmp_path, root_link):
    if root_link is not None:
        tree = ET.parse(gazebo_model)
        robot = tree.getroot()
        ET.SubElement(robot, "link", name=root_link)
        joint = ET.SubElement(robot, "joint", name="base_joint", type="fixed")
        ET.SubElement(joint, "parent", link=root_link)
        ET.SubElement(joint, "child", link="base")
        tree.write(gazebo_model)

    # Keep the official parser's output in the pytest capture for comparison.
    parsed = subprocess.run(
        ["gz", "sdf", "-p", gazebo_model], check=True, capture_output=True, text=True, timeout=30,
    )
    print(parsed.stdout)

    product = convert_model("gazebo", gazebo_model, tmp_path / "out")
    model = ET.parse(product).find("model")
    elbow = model.find("joint[@name='elbow'][@type='revolute']")
    assert elbow is not None
    assert elbow.findtext("child") == "forearm"
    base = elbow.findtext("parent")
    assert base in {"base", "base_footprint"}
    assert model.find(f"link[@name='{base}']/inertial") is not None

    static = model.findtext("static", default="false").strip().lower()
    world_joints = model.findall("joint[parent='world']")
    if root_link == "world":
        if static not in {"true", "1"}:
            anchor, = world_joints
            assert anchor.get("type") == "fixed"
            assert anchor.findtext("child") == base
    else:
        assert static in {"false", "0"}
        assert world_joints == []
