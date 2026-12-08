import re
import xml.etree.ElementTree as ET

import mujoco
import pytest

from asset_converter.backends.mujoco import convert_urdf


def _urdf(tmp_path, joint_type, bounds=()):
    path = tmp_path / "mechanism.urdf"
    inertial = """
        <inertial>
          <mass value="1"/>
          <inertia ixx="0.1" iyy="0.1" izz="0.1" ixy="0" ixz="0" iyz="0"/>
        </inertial>"""
    limit_xml = ""
    if bounds is not None:
        limit = ET.Element("limit", effort="8", velocity="2")
        for attr, value in zip(("lower", "upper"), bounds):
            if value is not None:
                limit.set(attr, str(value))
        limit_xml = ET.tostring(limit, encoding="unicode")
    path.write_text(f"""
        <robot name="mechanism">
          <link name="base">{inertial}</link>
          <link name="carriage">{inertial}</link>
          <joint name="guide" type="{joint_type}">
            <parent link="base"/><child link="carriage"/><axis xyz="0 0 1"/>
            {limit_xml}
            <dynamics damping="0.375" friction="0.125"/>
          </joint>
        </robot>
    """)
    return path


def _actuation(tmp_path, settings):
    path = tmp_path / "actuation.toml"
    path.write_text('schema_version = "1.0"\n[[joint]]\njoint = "guide"\n' + settings)
    return path


@pytest.mark.parametrize(("joint_type", "bounds"), [
    ("revolute", (-1.25, 0.75)),
    ("prismatic", (0.0, 0.18)),
    ("continuous", None),
])
def test_joint_limits_and_passive_dynamics(tmp_path, load_mjcf, joint_type, bounds):
    urdf = _urdf(tmp_path, joint_type, bounds or ())
    actuation = _actuation(
        tmp_path, 'mode = "passive"\n[joint.extras]\narmature_kgm2 = 0.0625\n'
    )
    path = convert_urdf(urdf, tmp_path / "out", actuation=actuation)

    joint = ET.parse(path).find("./worldbody//joint[@name='guide']")
    assert joint is not None
    assert joint.get("limited") == ("false" if bounds is None else "true")
    if bounds is None:
        assert "range" not in joint.attrib
    else:
        assert tuple(map(float, joint.attrib["range"].split())) == pytest.approx(bounds)

    model = load_mjcf(path)
    joint_id = model.joint("guide").id
    dof = model.jnt_dofadr[joint_id]
    assert bool(model.jnt_limited[joint_id]) == (bounds is not None)
    assert model.jnt_range[joint_id] == pytest.approx(bounds or (0.0, 0.0))
    assert model.dof_damping[dof] == pytest.approx(0.375)
    assert model.dof_frictionloss[dof] == pytest.approx(0.125)
    assert model.dof_armature[dof] == pytest.approx(0.0625)


@pytest.mark.parametrize("joint_type", ["revolute", "prismatic"])
@pytest.mark.parametrize("lock_position", [0.0, 0.5])
def test_equal_bounds_do_not_silently_unlock_joint(tmp_path, joint_type, lock_position):
    urdf = _urdf(tmp_path, joint_type, (lock_position, lock_position))
    out = tmp_path / "out"
    diagnostic = f"joint 'guide' needs lower < upper, got [{lock_position}, {lock_position}]"
    with pytest.raises(ValueError, match=re.escape(diagnostic) + r"\Z"):
        convert_urdf(urdf, out)
    assert not (out / "mechanism.xml").exists()


@pytest.mark.parametrize("joint_type", ["revolute", "prismatic"])
def test_lower_greater_than_upper_is_rejected(tmp_path, joint_type):
    urdf = _urdf(tmp_path, joint_type, (2, -1))
    out = tmp_path / "out"
    diagnostic = "joint 'guide' needs lower < upper, got [2, -1]"
    with pytest.raises(ValueError, match=re.escape(diagnostic) + r"\Z"):
        convert_urdf(urdf, out)
    assert not (out / "mechanism.xml").exists()


@pytest.mark.parametrize(("toml_value", "diagnostic"), [
    ("-0.125", "joint 'guide' extras.armature_kgm2 must be non-negative"),
    ('"invalid"', "joint 'guide' extras.armature_kgm2: must be a number, got 'invalid'"),
], ids=["negative", "non-numeric"])
def test_invalid_armature_is_rejected(tmp_path, toml_value, diagnostic):
    urdf = _urdf(tmp_path, "revolute", (-1, 1))
    actuation = _actuation(
        tmp_path, f'mode = "passive"\n[joint.extras]\narmature_kgm2 = {toml_value}\n'
    )
    out = tmp_path / "out"
    with pytest.raises(ValueError, match=re.escape(diagnostic) + r"\Z"):
        convert_urdf(urdf, out, actuation=actuation)
    assert not (out / "mechanism.xml").exists()


@pytest.mark.parametrize("joint_type", ["revolute", "prismatic"])
@pytest.mark.parametrize(("bounds", "expected_range"), [
    pytest.param(None, None, id="no-limit"),
    pytest.param((), None, id="no-bounds"),
    pytest.param((None, 0.75), (0.0, 0.75), id="no-lower"),
    pytest.param((-1.25, None), (-1.25, 0.0), id="no-upper"),
])
def test_joint_with_missing_limits(tmp_path, load_mjcf, joint_type, bounds, expected_range):
    urdf = _urdf(tmp_path, joint_type, bounds)
    path = convert_urdf(urdf, tmp_path / "out")
    joint = ET.parse(path).find("./worldbody//joint[@name='guide']")
    assert joint is not None
    assert joint.attrib["limited"] == ("false" if expected_range is None else "true")
    if expected_range is None:
        assert "range" not in joint.attrib
    else:
        assert tuple(map(float, joint.attrib["range"].split())) == pytest.approx(expected_range)
    model = load_mjcf(path)
    joint_id = model.joint("guide").id
    assert bool(model.jnt_limited[joint_id]) == (expected_range is not None)
    assert model.jnt_range[joint_id] == pytest.approx(expected_range or (0.0, 0.0))


def test_drive_target_missing_after_import_fails_before_mjcf_load(tmp_path, monkeypatch):
    # MuJoCo expands a planar joint into three joints. Its URDF name passes
    # actuation validation but cannot be used as an MJCF transmission target.
    urdf = _urdf(tmp_path, "planar")
    actuation = _actuation(tmp_path, 'mode = "velocity"\nkv_Nms_rad = 2.5\n')

    def unexpected_load(*args, **kwargs):
        pytest.fail("converter passed a missing drive target to the MJCF loader")

    monkeypatch.setattr(mujoco.MjModel, "from_xml_path", staticmethod(unexpected_load))
    out = tmp_path / "out"
    with pytest.raises(ValueError, match=r"\bguide\b"):
        convert_urdf(urdf, out, actuation=actuation)
    assert not (out / "mechanism.xml").exists()
