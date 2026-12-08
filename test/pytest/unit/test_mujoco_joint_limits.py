import xml.etree.ElementTree as ET

import mujoco
import pytest

from asset_converter.backends.mujoco import convert_urdf


def _urdf(tmp_path, joint_type, bounds=None):
    path = tmp_path / "mechanism.urdf"
    inertial = """
        <inertial>
          <mass value="1"/>
          <inertia ixx="0.1" iyy="0.1" izz="0.1" ixy="0" ixz="0" iyz="0"/>
        </inertial>"""
    range_attrs = "" if bounds is None else f'lower="{bounds[0]}" upper="{bounds[1]}"'
    path.write_text(f"""
        <robot name="mechanism">
          <link name="base">{inertial}</link>
          <link name="carriage">{inertial}</link>
          <joint name="guide" type="{joint_type}">
            <parent link="base"/><child link="carriage"/><axis xyz="0 0 1"/>
            <limit effort="8" velocity="2" {range_attrs}/>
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
    urdf = _urdf(tmp_path, joint_type, bounds)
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


@pytest.mark.parametrize("lock_position", [0.0, 0.5])
def test_equal_bounds_do_not_silently_unlock_joint(
    tmp_path, load_mjcf, capfd, recwarn, caplog, lock_position,
):
    urdf = _urdf(tmp_path, "revolute", (lock_position, lock_position))
    out = tmp_path / "out"
    try:
        path = convert_urdf(urdf, out)
    except ValueError as exc:
        diagnostic = str(exc)
        assert not (out / "mechanism.xml").exists()
    else:
        # #142 leaves rejection versus a narrow range to the owner.
        model = load_mjcf(path)
        joint_id = model.joint("guide").id
        assert model.jnt_limited[joint_id]
        lower, upper = model.jnt_range[joint_id]
        assert lower <= lock_position <= upper
        stdout, stderr = capfd.readouterr()
        warnings = [str(warning.message) for warning in recwarn]
        diagnostic = "\n".join([stdout, stderr, caplog.text, *warnings])

    assert "guide" in diagnostic
    assert any(word in diagnostic.lower() for word in ("limit", "range", "bound", "lower", "lock"))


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
