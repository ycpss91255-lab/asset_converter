import shutil
import xml.etree.ElementTree as ET
from itertools import pairwise

import pytest

from asset_converter.backends.gazebo import model as gazebo
from asset_converter.convert import ConvertError, convert_model


# Matches test_world_link.py::test_with_real_converter (world=False/True)
# and ::test_footprint_root_without_inertial (world=False).
@pytest.mark.skipif(shutil.which("gz") is None, reason="gz is missing from PATH")
@pytest.mark.parametrize(("root_link", "elbow_parent"), [
    pytest.param(None, "base", id="floating"),
    pytest.param("base_footprint", "base_footprint", id="floating-footprint"),
    pytest.param("world", "base", id="world-fixed"),
])
def test_sdf_base_attachment(gazebo_model, tmp_path, root_link, elbow_parent):
    if root_link is not None:
        tree = ET.parse(gazebo_model)
        robot = tree.getroot()
        ET.SubElement(robot, "link", name=root_link)
        joint = ET.SubElement(robot, "joint", name="base_joint", type="fixed")
        ET.SubElement(joint, "parent", link=root_link)
        ET.SubElement(joint, "child", link="base")
        tree.write(gazebo_model)

    product = convert_model("gazebo", gazebo_model, tmp_path / "out")
    model = ET.parse(product).find("model")
    elbow = model.find("joint[@name='elbow'][@type='revolute']")
    assert elbow is not None
    assert elbow.findtext("child") == "forearm"
    assert elbow.findtext("parent") == elbow_parent
    assert model.find(f"link[@name='{elbow_parent}']/inertial") is not None

    static = model.findtext("static", default="false").strip().lower()
    world_joints = model.findall("joint[parent='world']")
    assert static in {"false", "0"}
    if root_link == "world":
        anchor, = world_joints
        assert anchor.get("name") == "base_joint"
        assert anchor.get("type") == "fixed"
        assert anchor.findtext("child") == "base"
    else:
        assert world_joints == []


def test_undeclared_world_parent_rejected_before_gz(gazebo_model, tmp_path, monkeypatch):
    tree = ET.parse(gazebo_model)
    joint = ET.SubElement(tree.getroot(), "joint", name="base_joint", type="fixed")
    ET.SubElement(joint, "parent", link="world")
    ET.SubElement(joint, "child", link="base")
    tree.write(gazebo_model)

    def unexpected_gz(option, path):
        pytest.fail(f"gz sdf {option} called for undeclared world link")

    monkeypatch.setattr(gazebo, "_gz_sdf", unexpected_gz)
    with pytest.raises(ConvertError, match="unknown parent link 'world'"):
        convert_model("gazebo", gazebo_model, tmp_path / "out")


@pytest.mark.parametrize(("links", "massive_links", "invalid_link"), [
    pytest.param(("base_footprint", "empty_child"), (), "base_footprint", id="empty-root-and-child"),
    pytest.param(("base", "spacer", "mount"), ("base", "mount"), "spacer", id="non-root"),
])
def test_empty_link_rejected_before_gz(tmp_path, monkeypatch, links, massive_links, invalid_link):
    robot = ET.Element("robot", name="arm")
    for name in links:
        link = ET.SubElement(robot, "link", name=name)
        if name in massive_links:
            link.append(ET.fromstring('<inertial><mass value="1"/>'
                                      '<inertia ixx="1" iyy="1" izz="1" ixy="0" ixz="0" iyz="0"/>'
                                      '</inertial>'))
    for parent, child in pairwise(links):
        joint = ET.SubElement(robot, "joint", name=f"{child}_joint", type="fixed")
        ET.SubElement(joint, "parent", link=parent)
        ET.SubElement(joint, "child", link=child)
    urdf = tmp_path / "arm.urdf"
    ET.ElementTree(robot).write(urdf)

    def unexpected_gz(option, path):
        pytest.fail(f"gz sdf {option} called for invalid link {invalid_link}")

    monkeypatch.setattr(gazebo, "_gz_sdf", unexpected_gz)
    out = tmp_path / "out"
    with pytest.raises(ConvertError, match=rf"\b{invalid_link}\b.*\binertial\b"):
        convert_model("gazebo", urdf, out)
    assert not out.exists()
