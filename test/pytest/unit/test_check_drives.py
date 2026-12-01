"""Drive checker (asset_converter#77): output USD vs actuation.toml."""

import textwrap

import pytest
from pxr import Usd, UsdPhysics

from asset_converter.checks.drives import check_drives
from asset_converter.convert import convert_urdf

_INERTIAL = (
    '<inertial><mass value="1"/>'
    '<inertia ixx="1" ixy="0" ixz="0" iyy="1" iyz="0" izz="1"/></inertial>'
)
_LIMIT = '<limit lower="-1" upper="1" effort="10" velocity="1"/>'


def _revolute(name, child):
    return (
        f'<joint name="{name}" type="revolute"><parent link="base_link"/>'
        f'<child link="{child}"/><axis xyz="0 0 1"/>{_LIMIT}'
    )


# rp: position; pv: prismatic velocity; re: effort; rpas: listed passive;
# free: unlisted; fx: fixed; mim: mimic of rp.
_URDF = f"""<?xml version="1.0"?>
<robot name="r">
  <link name="base_link">{_INERTIAL}</link>
  {''.join(f'<link name="{n}">{_INERTIAL}</link>' for n in "abcdefg")}
  {_revolute("rp", "a")}</joint>
  <joint name="pv" type="prismatic"><parent link="base_link"/><child link="b"/>
    <axis xyz="1 0 0"/>{_LIMIT}</joint>
  {_revolute("re", "c")}</joint>
  {_revolute("rpas", "d")}</joint>
  {_revolute("free", "e")}</joint>
  <joint name="fx" type="fixed"><parent link="base_link"/><child link="f"/></joint>
  {_revolute("mim", "g")}<mimic joint="rp"/></joint>
</robot>"""

_TOML = """
schema_version = "1.0"
[[joint]]
joint = "rp"
mode = "position"
kp_Nm_rad = 100
kd_Nms_rad = 4
[[joint]]
joint = "pv"
mode = "velocity"
kv_Nms_rad = 3
[[joint]]
joint = "re"
mode = "effort"
[[joint]]
joint = "rpas"
mode = "passive"
"""


@pytest.fixture
def case(tmp_path):
    (tmp_path / "r.urdf").write_text(_URDF)
    toml = tmp_path / "actuation.toml"
    toml.write_text(textwrap.dedent(_TOML))
    out = convert_urdf(tmp_path / "r.urdf", tmp_path / "out", actuation=toml)
    return out, toml


def _joint(stage, name):
    for prim in stage.Traverse():
        if (prim.GetDisplayName() or prim.GetName()) == name:
            return prim
    raise KeyError(name)


def _tamper(out, fn):
    stage = Usd.Stage.Open(str(out))
    fn(stage)
    for layer in stage.GetUsedLayers():
        if layer.dirty:
            layer.Save()


def test_converted_output_passes(case):
    out, toml = case
    assert check_drives(out, toml) == []


def test_changed_damping_names_joint_and_field(case):
    out, toml = case

    def edit(stage):
        UsdPhysics.DriveAPI(_joint(stage, "rp"), "angular").GetDampingAttr().Set(9.0)

    _tamper(out, edit)
    (m,) = check_drives(out, toml)
    assert (m.joint, m.field) == ("rp", "damping")
    assert "rp" in str(m) and "damping" in str(m)


def test_changed_stiffness_on_linear_joint(case):
    out, toml = case

    def edit(stage):
        UsdPhysics.DriveAPI(_joint(stage, "pv"), "linear").GetStiffnessAttr().Set(5.0)

    _tamper(out, edit)
    assert [(m.joint, m.field) for m in check_drives(out, toml)] == [
        ("pv", "stiffness")
    ]


def test_removed_drive_api_is_reported(case):
    out, toml = case
    _tamper(out, lambda s: _joint(s, "re").RemoveAPI(UsdPhysics.DriveAPI, "angular"))
    (m,) = check_drives(out, toml)
    assert (m.joint, m.field) == ("re", "DriveAPI")


def test_drive_on_passive_joint_is_reported(case):
    out, toml = case
    for name in ("rpas", "free"):
        _tamper(
            out,
            lambda s, n=name: UsdPhysics.DriveAPI.Apply(_joint(s, n), "angular"),
        )
    got = sorted((m.joint, m.field) for m in check_drives(out, toml))
    assert got == [("free", "DriveAPI"), ("rpas", "DriveAPI")]


def test_wrong_drive_type_is_reported(case):
    out, toml = case

    def edit(stage):
        UsdPhysics.DriveAPI(_joint(stage, "rp"), "angular").GetTypeAttr().Set(
            "acceleration"
        )

    _tamper(out, edit)
    (m,) = check_drives(out, toml)
    assert (m.joint, m.field) == ("rp", "type")


def test_wrong_axis_instance_is_reported(case):
    out, toml = case

    def edit(stage):
        prim = _joint(stage, "pv")
        prim.RemoveAPI(UsdPhysics.DriveAPI, "linear")
        UsdPhysics.DriveAPI.Apply(prim, "angular")

    _tamper(out, edit)
    assert {m.joint for m in check_drives(out, toml)} == {"pv"}


def test_toml_change_makes_check_fail(case, tmp_path):
    out, toml = case
    toml.write_text(textwrap.dedent(_TOML).replace("kp_Nm_rad = 100", "kp_Nm_rad = 200"))
    (m,) = check_drives(out, toml)
    assert (m.joint, m.field) == ("rp", "stiffness")


def test_toml_joint_missing_from_usd_is_reported(case, tmp_path):
    out, toml = case
    toml.write_text(
        textwrap.dedent(_TOML) + '[[joint]]\njoint = "ghost"\nmode = "effort"\n'
    )
    assert [(m.joint, m.field) for m in check_drives(out, toml)] == [
        ("ghost", "joint")
    ]


def test_all_mismatches_reported_at_once(case):
    out, toml = case

    def edit(stage):
        UsdPhysics.DriveAPI(_joint(stage, "rp"), "angular").GetDampingAttr().Set(9.0)
        UsdPhysics.DriveAPI(_joint(stage, "pv"), "linear").GetDampingAttr().Set(9.0)

    _tamper(out, edit)
    assert {m.joint for m in check_drives(out, toml)} == {"rp", "pv"}


def _list_in_toml(toml, name):
    # the converter rejects a mimic/fixed joint in actuation.toml, so list it
    # only after conversion: the checker must still demand no DriveAPI there
    toml.write_text(
        toml.read_text() + f'[[joint]]\njoint = "{name}"\nmode = "effort"\n'
    )


@pytest.mark.parametrize("name", ["mim", "fx"])
def test_drive_on_mimic_or_fixed_joint_is_reported(case, name):
    out, toml = case
    _list_in_toml(toml, name)
    assert check_drives(out, toml) == []  # converter wrote no drive there
    _tamper(out, lambda s: UsdPhysics.DriveAPI.Apply(_joint(s, name), "angular"))
    (m,) = check_drives(out, toml)
    assert (m.joint, m.field) == (name, "DriveAPI")
