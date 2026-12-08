import textwrap

import pytest

from asset_converter.frontends.actuation import ActuationError, load_actuation
from asset_converter.ir.model import Drive

_URDF = """<?xml version="1.0"?>
<robot name="r">
  <link name="base_link"/><link name="a"/><link name="b"/><link name="c"/>
  <joint name="rj" type="revolute"><parent link="base_link"/><child link="a"/>
    <axis xyz="0 0 1"/><limit lower="-1" upper="1" effort="1" velocity="1"/></joint>
  <joint name="fx" type="fixed"><parent link="base_link"/><child link="b"/></joint>
  <joint name="mim" type="revolute"><parent link="base_link"/><child link="c"/>
    <axis xyz="0 0 1"/><limit lower="-1" upper="1" effort="1" velocity="1"/>
    <mimic joint="rj"/></joint>
</robot>"""


def _toml(tmp_path, body, header='schema_version = "1.0"\n'):
    p = tmp_path / "actuation.toml"
    p.write_text(header + textwrap.dedent(body))
    return p


def _urdf(tmp_path):
    p = tmp_path / "r.urdf"
    p.write_text(_URDF)
    return p


def test_all_modes_parse_to_ir_drives(tmp_path):
    p = _toml(
        tmp_path,
        """
        [[joint]]
        joint = "v"
        mode = "velocity"
        kv_Nms_rad = 0.5
        [joint.extras]
        velocity_tau_s = 0.1
        [[joint]]
        joint = "p"
        mode = "position"
        kp_Nm_rad = 10
        kd_Nms_rad = 0
        [[joint]]
        joint = "e"
        mode = "effort"
        [[joint]]
        joint = "x"
        mode = "passive"
        [joint.extras]
        armature_kgm2 = 0.01
        """,
    )
    assert load_actuation(p) == {
        "v": Drive("velocity", kv_Nms_rad=0.5, extras={"velocity_tau_s": 0.1}),
        "p": Drive("position", kp_Nm_rad=10.0, kd_Nms_rad=0.0),
        "e": Drive("effort"),
        "x": Drive("passive", extras={"armature_kgm2": 0.01}),
    }


@pytest.mark.parametrize(
    "body, needle",
    [
        ('[[joint]]\nmode = "passive"\n', "joint[0].joint: missing"),
        ('[[joint]]\njoint = "v"\n', "joint[0].mode: missing"),
        ('[[joint]]\njoint = "v"\nmode = "servo"\n', "joint[0].mode: must be one of"),
        ('[[joint]]\njoint = "v"\nmode = "velocity"\n', "joint[0].kv_Nms_rad: missing"),
        (
            '[[joint]]\njoint = "p"\nmode = "position"\nkp_Nm_rad = 1\n',
            "joint[0].kd_Nms_rad: missing",
        ),
        (
            '[[joint]]\njoint = "v"\nmode = "velocity"\nkv_Nms_rad = 1\nkp_Nm_rad = 1\n',
            "joint[0].kp_Nm_rad: not allowed for mode 'velocity'",
        ),
        (
            '[[joint]]\njoint = "e"\nmode = "effort"\nkv_Nms_rad = 1\n',
            "joint[0].kv_Nms_rad: not allowed for mode 'effort'",
        ),
        (
            '[[joint]]\njoint = "x"\nmode = "passive"\nkd_Nms_rad = 1\n',
            "joint[0].kd_Nms_rad: not allowed for mode 'passive'",
        ),
        (
            '[[joint]]\njoint = "v"\nmode = "velocity"\nkv_Nms_rad = 1\nbogus = 1\n',
            "joint[0].bogus: unknown field",
        ),
        (
            '[[joint]]\njoint = "v"\nmode = "velocity"\nkv_Nms_rad = 1\n[joint.mujoco]\nx = 1\n',
            "joint[0].mujoco: unknown field",
        ),
        (
            '[[joint]]\njoint = "v"\nmode = "velocity"\nkv_Nms_rad = 0\n',
            "joint[0].kv_Nms_rad: must be > 0",
        ),
        (
            '[[joint]]\njoint = "v"\nmode = "velocity"\nkv_Nms_rad = -1\n',
            "joint[0].kv_Nms_rad: must be > 0",
        ),
        (
            '[[joint]]\njoint = "v"\nmode = "velocity"\nkv_Nms_rad = nan\n',
            "joint[0].kv_Nms_rad: must be finite",
        ),
        (
            '[[joint]]\njoint = "v"\nmode = "velocity"\nkv_Nms_rad = inf\n',
            "joint[0].kv_Nms_rad: must be finite",
        ),
        (
            '[[joint]]\njoint = "v"\nmode = "velocity"\nkv_Nms_rad = "a"\n',
            "joint[0].kv_Nms_rad: must be a number",
        ),
        (
            '[[joint]]\njoint = "v"\nmode = "velocity"\nkv_Nms_rad = true\n',
            "joint[0].kv_Nms_rad: must be a number",
        ),
        (
            '[[joint]]\njoint = "p"\nmode = "position"\nkp_Nm_rad = 0\nkd_Nms_rad = 1\n',
            "joint[0].kp_Nm_rad: must be > 0",
        ),
        (
            '[[joint]]\njoint = "p"\nmode = "position"\nkp_Nm_rad = 1\nkd_Nms_rad = -1\n',
            "joint[0].kd_Nms_rad: must be >= 0",
        ),
        (
            '[[joint]]\njoint = "e"\nmode = "effort"\nextras = 3\n',
            "joint[0].extras: must be a table",
        ),
        (
            '[[joint]]\njoint = "e"\nmode = "effort"\n[[joint]]\njoint = "e"\nmode = "passive"\n',
            "joint[1].joint: duplicate joint 'e'",
        ),
        ('[[joint]]\njoint = ""\nmode = "passive"\n', "joint[0].joint: must be a non-empty"),
        ("bogus = 1\n", "bogus: unknown field"),
        ("", "joint: no [[joint]] entries"),
        ("joint = 3\n", "joint: must be an array of tables"),
    ],
)
def test_invalid_reports_the_field(tmp_path, body, needle):
    p = _toml(tmp_path, body)
    with pytest.raises(ActuationError, match="actuation.toml") as e:
        load_actuation(p)
    assert needle in str(e.value)


@pytest.mark.parametrize("header", ["", 'schema_version = "2.0"\n', "schema_version = 1\n"])
def test_bad_schema_version(tmp_path, header):
    p = _toml(tmp_path, '[[joint]]\njoint = "x"\nmode = "passive"\n', header=header)
    with pytest.raises(ActuationError, match="schema_version"):
        load_actuation(p)


def test_all_errors_listed_at_once(tmp_path):
    p = _toml(
        tmp_path,
        """
        [[joint]]
        joint = "a"
        mode = "velocity"
        [[joint]]
        joint = "b"
        mode = "servo"
        [[joint]]
        joint = "a"
        mode = "effort"
        kp_Nm_rad = 1
        """,
        header="",
    )
    with pytest.raises(ActuationError) as e:
        load_actuation(p)
    msg = str(e.value)
    for needle in (
        "schema_version: missing",
        "joint[0].kv_Nms_rad: missing",
        "joint[1].mode",
        "joint[2].joint: duplicate",
        "joint[2].kp_Nm_rad: not allowed",
    ):
        assert needle in msg
    assert "5 error(s)" in msg


def test_invalid_toml_and_missing_file(tmp_path):
    bad = tmp_path / "bad.toml"
    bad.write_text("not = = toml")
    with pytest.raises(ActuationError, match="invalid TOML"):
        load_actuation(bad)
    with pytest.raises(ActuationError, match="cannot read"):
        load_actuation(tmp_path / "nope.toml")


def test_urdf_joint_checks(tmp_path):
    p = _toml(
        tmp_path,
        """
        [[joint]]
        joint = "ghost"
        mode = "passive"
        [[joint]]
        joint = "fx"
        mode = "passive"
        [[joint]]
        joint = "mim"
        mode = "effort"
        [[joint]]
        joint = "rj"
        mode = "effort"
        """,
    )
    with pytest.raises(ActuationError) as e:
        load_actuation(p, urdf=_urdf(tmp_path))
    msg = str(e.value)
    assert "joint[0].joint: no joint 'ghost' in the URDF" in msg
    assert "joint[1].joint: 'fx' is a fixed joint" in msg
    assert "joint[2].joint: 'mim' is a mimic joint" in msg
    assert "joint[3]" not in msg
    assert "3 error(s)" in msg
    # without a URDF the same file is only syntax-checked
    assert set(load_actuation(p)) == {"ghost", "fx", "mim", "rj"}
