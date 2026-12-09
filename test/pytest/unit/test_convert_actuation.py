import math
import textwrap

import pytest
from pxr import Sdf, Usd, UsdPhysics

from asset_converter.convert import convert_urdf
from asset_converter.drive import DriveError, urdf_joint_name
from asset_converter.frontends.actuation import ActuationError

_INERTIAL = (
    '<inertial><mass value="1"/>'
    '<inertia ixx="1" ixy="0" ixz="0" iyy="1" iyz="0" izz="1"/></inertial>'
)
_LIMIT = '<limit lower="-1" upper="1" effort="10" velocity="1"/>'

# rj/pj: actuated; fx: fixed; mim: mimic of rj; free: revolute, never listed.
_URDF = f"""<?xml version="1.0"?>
<robot name="r">
  <link name="base_link">{_INERTIAL}</link>
  <link name="a">{_INERTIAL}</link><link name="b">{_INERTIAL}</link>
  <link name="c">{_INERTIAL}</link><link name="d">{_INERTIAL}</link>
  <link name="e">{_INERTIAL}</link>
  <joint name="rj" type="revolute"><parent link="base_link"/><child link="a"/>
    <axis xyz="0 0 1"/>{_LIMIT}<dynamics damping="0.5"/></joint>
  <joint name="pj" type="prismatic"><parent link="base_link"/><child link="b"/>
    <axis xyz="1 0 0"/>{_LIMIT}</joint>
  <joint name="fx" type="fixed"><parent link="base_link"/><child link="c"/></joint>
  <joint name="mim" type="revolute"><parent link="base_link"/><child link="d"/>
    <axis xyz="0 0 1"/>{_LIMIT}<mimic joint="rj"/></joint>
  <joint name="free" type="revolute"><parent link="base_link"/><child link="e"/>
    <axis xyz="0 0 1"/>{_LIMIT}</joint>
</robot>"""

_TOML = """
schema_version = "1.0"

[[joint]]
joint = "rj"
mode = "position"
kp_Nm_rad = 100
kd_Nms_rad = 4

[[joint]]
joint = "pj"
mode = "velocity"
kv_Nms_rad = 3
"""


def _write(tmp_path, toml=_TOML, name="actuation.toml", *, urdf_xml=_URDF):
    (tmp_path / "r.urdf").write_text(urdf_xml)
    p = tmp_path / name
    p.write_text(textwrap.dedent(toml))
    return tmp_path / "r.urdf", p


def _drives(usd_path):
    """{URDF joint: {axis: (stiffness, damping, maxForce)}} read from the USD."""
    stage = Usd.Stage.Open(str(usd_path))
    result = {}
    for prim in stage.Traverse():
        for schema in prim.GetAppliedSchemas():
            if schema.startswith("PhysicsDriveAPI:"):
                axis = schema.split(":", 1)[1]
                d = UsdPhysics.DriveAPI(prim, axis)
                result.setdefault(urdf_joint_name(prim), {})[axis] = (
                    d.GetStiffnessAttr().Get(),
                    d.GetDampingAttr().Get(),
                    d.GetMaxForceAttr().Get(),
                )
    return result


def test_actuation_toml_drives_written_and_rest_passive(tmp_path):
    urdf, toml = _write(tmp_path)
    out = convert_urdf(urdf, tmp_path / "out", actuation=toml)
    drives = _drives(out)
    assert set(drives) == {"rj", "pj"}  # fixed, mimic, unlisted: no drive
    s, d, f = drives["rj"]["angular"]
    assert s == pytest.approx(100 * math.pi / 180)
    assert d == pytest.approx(4 * math.pi / 180)
    assert f == pytest.approx(10)
    assert drives["pj"]["linear"] == (
        0.0, pytest.approx(3.0), pytest.approx(10)
    )


def test_without_actuation_toml_urdf_defaults_are_kept(tmp_path):
    urdf, _ = _write(tmp_path)
    out = convert_urdf(urdf, tmp_path / "out")
    drives = _drives(out)
    # #21 behaviour: every non-fixed, non-mimic joint is driven from the URDF
    assert set(drives) == {"rj", "pj", "free"}
    # the converter already scales URDF damping to per degree
    assert drives["rj"]["angular"][1] == pytest.approx(0.5 * math.pi / 180)


def test_isaac_writes_armature_on_configured_joints(tmp_path, capsys):
    cases = [("rj", "angular", 0.012), ("pj", "linear", 0.0)]
    toml = 'schema_version = "1.0"\n'
    for name, _, value in cases:
        toml += (f'[[joint]]\njoint = "{name}"\nmode = "effort"\n'
                 f'[joint.extras]\narmature_kgm2 = {value}\n')
    urdf, actuation = _write(tmp_path, toml)
    out = convert_urdf(urdf, tmp_path / "out", actuation=actuation)
    stage = Usd.Stage.Open(str(out))
    joints = {urdf_joint_name(p): p for p in stage.Traverse() if p.IsA(UsdPhysics.Joint)}
    for name, axis, value in cases:
        prim = joints[name]
        schemas = prim.GetMetadata("apiSchemas").GetAppliedItems()
        assert "PhysxJointAPI" in schemas
        assert f"PhysicsDriveAPI:{axis}" in schemas
        attr = prim.GetAttribute("physxJoint:armature")
        assert attr and attr.HasAuthoredValueOpinion()
        assert not attr.IsCustom()
        assert attr.GetTypeName() == Sdf.ValueTypeNames.Float
        assert attr.Get() == pytest.approx(value)
    unconfigured = joints["free"].GetAttribute("physxJoint:armature")
    assert not (unconfigured and unconfigured.HasAuthoredValueOpinion())
    assert "conversion-loss:" not in capsys.readouterr().err


@pytest.mark.parametrize("free_config", [
    pytest.param('mode = "effort"', id="driven-without-toml-limit"),
    pytest.param('mode = "passive"\n[joint.extras]\nvelocity_limit_rad_s = 4.0',
                 id="passive-with-toml-limit"),
])
def test_isaac_writes_max_joint_velocity_from_actuation(tmp_path, free_config):
    # URDF velocity is 1 on every movable joint, distinct from each TOML cap.
    wheel = f"""
      <link name="wheel">{_INERTIAL}</link>
      <joint name="wheel_joint" type="continuous">
        <parent link="base_link"/><child link="wheel"/><axis xyz="0 0 1"/>
        <limit effort="10" velocity="1"/>
      </joint>
    """
    urdf, toml = _write(tmp_path, """
        schema_version = "1.0"
        [[joint]]
        joint = "rj"
        mode = "position"
        kp_Nm_rad = 100
        kd_Nms_rad = 4
        [joint.extras]
        velocity_limit_rad_s = 12.5
        [[joint]]
        joint = "pj"
        mode = "effort"
        [joint.extras]
        velocity_limit_m_s = 0.375
        [[joint]]
        joint = "wheel_joint"
        mode = "velocity"
        kv_Nms_rad = 3
        [joint.extras]
        velocity_limit_rad_s = 15.0
        [[joint]]
        joint = "free"
    """ + free_config, urdf_xml=_URDF.replace("</robot>", wheel + "</robot>"))
    stage = Usd.Stage.Open(str(convert_urdf(urdf, tmp_path / "out", actuation=toml)))
    joints = {urdf_joint_name(p): p for p in stage.Traverse() if p.IsA(UsdPhysics.Joint)}
    attr_name = "physxJoint:maxJointVelocity"
    expected = {"rj": math.degrees(12.5), "pj": 0.375, "wheel_joint": math.degrees(15.0)}
    for name, value in expected.items():
        attr = joints[name].GetAttribute(attr_name)
        assert attr and attr.HasAuthoredValueOpinion(), name
        assert "PhysxJointAPI" in joints[name].GetMetadata("apiSchemas").GetAppliedItems()
        assert not attr.IsCustom()
        assert attr.GetTypeName() == Sdf.ValueTypeNames.Float
        assert attr.Get() == pytest.approx(value)
    assert "free" in joints
    for name in joints.keys() - expected.keys():
        attr = joints[name].GetAttribute(attr_name)
        assert not (attr and attr.HasAuthoredValueOpinion()), name


@pytest.mark.parametrize(("joint", "key"), [
    ("rj", "velocity_limit_rad_s"),
    ("pj", "velocity_limit_m_s"),
])
def test_isaac_rejects_negative_joint_velocity_limit(tmp_path, joint, key):
    urdf, toml = _write(tmp_path, f"""
        schema_version = "1.0"
        [[joint]]
        joint = "{joint}"
        mode = "effort"
        [joint.extras]
        {key} = -0.5
    """)
    with pytest.raises(DriveError) as exc:
        convert_urdf(urdf, tmp_path / "out", actuation=toml)
    assert str(exc.value) == f"{joint}.{key}: must be >= 0"


@pytest.mark.parametrize(
    "joint, needle, extras",
    [
        ("ghost", "no joint 'ghost'", ""),
        ("fx", "fixed joint", ""),
        ("mim", "mimic joint", ""),
        pytest.param("ghost", "no joint 'ghost'", "[joint.extras]\narmature_kgm2 = 0.012\n",
                     id="armature-missing-joint"),
        pytest.param("fx", "'fx' is a fixed joint", "[joint.extras]\narmature_kgm2 = 0.012\n",
                     id="armature-fixed-joint"),
    ],
)
def test_invalid_actuation_fails_before_conversion(tmp_path, joint, needle, extras):
    urdf, toml = _write(
        tmp_path, f'schema_version = "1.0"\n[[joint]]\njoint = "{joint}"\nmode = "effort"\n{extras}'
    )
    with pytest.raises(ActuationError, match="actuation.toml") as e:
        convert_urdf(urdf, tmp_path / "out", actuation=toml)
    assert needle in str(e.value)
    assert not (tmp_path / "out").exists()


def test_syntax_error_in_actuation_fails_before_conversion(tmp_path):
    urdf, toml = _write(
        tmp_path, 'schema_version = "1.0"\n[[joint]]\njoint = "rj"\nmode = "velocity"\n'
    )
    with pytest.raises(ActuationError, match="kv_Nms_rad: missing"):
        convert_urdf(urdf, tmp_path / "out", actuation=toml)
    assert not (tmp_path / "out").exists()


def test_same_input_gives_byte_identical_output(tmp_path):
    results = []
    for run in ("a", "b"):
        root = tmp_path / run
        root.mkdir()
        urdf, toml = _write(root)
        out = convert_urdf(urdf, root / "out", actuation=toml)
        files = sorted(p for p in (root / "out").rglob("*") if p.is_file())
        results.append({str(p.relative_to(root / "out")): p.read_bytes() for p in files})
    assert results[0].keys() == results[1].keys()
    assert any(k.endswith(".usda") for k in results[0])
    assert results[0] == results[1]
