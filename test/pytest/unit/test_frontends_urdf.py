import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

from asset_converter.errors import ConvertError
from asset_converter.ir.model import Inertial, JointLimit, Pose, Robot


ARM = Path(__file__).resolve().parents[1] / "fixtures" / "gazebo" / "arm.urdf"


def test_load_model_preserves_link_inertial_and_joint_frames(tmp_path):
    from asset_converter.frontends.urdf import load_model

    source = tmp_path / "fixture.urdf"
    source.write_text("""
        <robot name="table">
          <link name="world"/>
          <link name="top">
            <inertial>
              <origin xyz="0.01 -0.02 0.03"/>
              <mass value="2.5"/>
              <inertia ixx="0.3" iyy="0.4" izz="0.5" ixy="0.01" ixz="-0.02" iyz="0.03"/>
            </inertial>
          </link>
          <joint name="mount" type="fixed">
            <parent link="world"/><child link="top"/>
            <origin xyz="1 2 3" rpy="0.1 -0.2 0.3"/>
          </joint>
        </robot>
    """)
    robot = load_model(source)

    assert isinstance(robot, Robot)
    assert robot.name == "table"
    assert robot.root == "world"
    assert {link.name: link.inertial for link in robot.links} == {
        "world": None,
        "top": Inertial(mass=2.5, com=(0.01, -0.02, 0.03),
                        inertia=(0.3, 0.01, -0.02, 0.4, 0.03, 0.5)),
    }
    mount, = robot.joints
    assert (mount.name, mount.type, mount.parent, mount.child) == ("mount", "fixed", "world", "top")
    assert mount.origin == Pose(xyz=(1, 2, 3), rpy=(0.1, -0.2, 0.3))
    assert mount.limit is None


def test_load_model_preserves_joint_axis_limits_and_dynamics_in_si():
    from asset_converter.frontends.urdf import load_model

    robot = load_model(ARM)
    elbow = next(joint for joint in robot.joints if joint.name == "elbow")
    assert elbow.type == "revolute"
    assert elbow.axis == (0, 1, 0)
    assert elbow.origin == Pose()
    assert elbow.limit == JointLimit(lower=-0.75, upper=1.25, effort=12, velocity=2.5)
    assert elbow.dynamics.damping == 0.3
    assert elbow.dynamics.friction == 0.07


@pytest.mark.parametrize(("attributes", "multiplier", "offset"), [
    ('multiplier="-2" offset="0.125"', -2, 0.125),
    ("", 1, 0),
])
def test_load_model_preserves_mimic_relation(tmp_path, attributes, multiplier, offset):
    from asset_converter.frontends.urdf import load_model

    source = tmp_path / "gripper.urdf"
    source.write_text(f"""
        <robot name="gripper">
          <link name="base"/><link name="left"/><link name="right"/>
          <joint name="drive" type="prismatic">
            <parent link="base"/><child link="left"/>
            <limit lower="0" upper="0.2" effort="2" velocity="0.1"/>
          </joint>
          <joint name="follower" type="prismatic">
            <parent link="base"/><child link="right"/>
            <limit lower="-0.4" upper="0.2" effort="2" velocity="0.2"/>
            <mimic joint="drive" {attributes}/>
          </joint>
        </robot>
    """)
    joints = {joint.name: joint for joint in load_model(source).joints}
    assert joints["drive"].mimic is None
    mimic = joints["follower"].mimic
    assert (mimic.joint, mimic.multiplier, mimic.offset) == ("drive", multiplier, offset)


def test_load_model_resolves_named_and_inline_visual_materials(tmp_path):
    from asset_converter.frontends.urdf import load_model

    source = tmp_path / "panel.urdf"
    source.write_text("""
        <robot name="panel">
          <material name="paint"><color rgba="0.2 0.4 0.6 0.8"/></material>
          <link name="base">
            <visual name="face">
              <geometry><box size="1 1 0.1"/></geometry><material name="paint"/>
            </visual>
            <visual name="lamp">
              <geometry><sphere radius="0.05"/></geometry>
              <material name="amber"><color rgba="1 0.5 0 1"/></material>
            </visual>
          </link>
        </robot>
    """)
    base, = load_model(source).links
    materials = {v.name: (v.material.name, v.material.rgba) for v in base.visuals}
    assert materials == {
        "face": ("paint", (0.2, 0.4, 0.6, 0.8)),
        "lamp": ("amber", (1, 0.5, 0, 1)),
    }


@pytest.mark.parametrize(("args", "expected_link"), [
    ({}, "front_camera"),
    ({"position": "rear", "device": "lidar"}, "rear_lidar"),
])
def test_load_model_expands_xacro_args_into_robot(tmp_path, args, expected_link):
    from asset_converter.frontends.urdf import load_model

    source = tmp_path / "rig.urdf.xacro"
    source.write_text("""
        <robot name="rig" xmlns:xacro="http://www.ros.org/wiki/xacro">
          <xacro:arg name="position" default="front"/>
          <xacro:arg name="device" default="camera"/>
          <link name="base"/>
          <xacro:macro name="mount" params="name">
            <link name="${name}"/>
            <joint name="${name}_mount" type="fixed">
              <parent link="base"/><child link="${name}"/>
            </joint>
          </xacro:macro>
          <xacro:mount name="$(arg position)_$(arg device)"/>
        </robot>
    """)
    robot = load_model(source, xacro_args=args)

    assert isinstance(robot, Robot)
    assert {link.name for link in robot.links} == {"base", expected_link}
    joint, = robot.joints
    assert (joint.name, joint.parent, joint.child) == (expected_link + "_mount", "base", expected_link)


def test_load_model_reports_malformed_urdf_path(tmp_path):
    from asset_converter.frontends.urdf import load_model

    source = tmp_path / "broken.urdf"
    source.write_text('<robot name="broken"><link name="base"></robot>')
    with pytest.raises(ValueError, match=r"broken\.urdf"):
        load_model(source)


@pytest.mark.parametrize("endpoint", ["parent", "child"])
def test_load_model_rejects_unknown_joint_link(gazebo_model, endpoint):
    from asset_converter.frontends.urdf import load_model

    tree = ET.parse(gazebo_model)
    tree.find(f"joint[@name='elbow']/{endpoint}").set("link", "missing")
    tree.write(gazebo_model)
    with pytest.raises(ConvertError, match=rf"joint 'elbow' has unknown {endpoint} link 'missing'"):
        load_model(gazebo_model)


def test_load_model_rejects_duplicate_link_name(tmp_path):
    from asset_converter.frontends.urdf import load_model

    source = tmp_path / "duplicate.urdf"
    source.write_text('<robot name="rig"><link name="base"/><link name="base"/></robot>')
    with pytest.raises(ConvertError, match="links: duplicate name 'base'"):
        load_model(source)


@pytest.mark.parametrize("target", ["isaac", "gazebo", "mujoco"])
def test_backend_model_input_contains_robot_ir(target):
    from asset_converter.model_input import load_model

    model = load_model(target, ARM, packages=None)

    assert isinstance(model.robot, Robot)
    assert model.robot.root == "base"
    assert {joint.name for joint in model.robot.joints} == {"elbow", "mount_joint"}
