import subprocess
import textwrap

import pytest
from pxr import Usd, UsdPhysics

from asset_converter.frontends.urdf import load_model
from asset_converter.world_link import (
    apply_world_link_rule,
    WorldLinkError,
    find_synthetic_root_joint,
    remove_synthetic_root_joint,
    urdf_has_world_link,
)

LINK = '<link name="{n}"><inertial><mass value="1"/><inertia ixx="1" iyy="1" izz="1" ixy="0" ixz="0" iyz="0"/></inertial><collision><geometry><box size="1 1 1"/></geometry></collision></link>'


def _urdf(tmp_path, body, name="r.urdf"):
    p = tmp_path / name
    p.write_text(f'<robot name="r">{body}</robot>')
    return p


MOBILE = LINK.format(n="base_link") + LINK.format(n="wheel") + (
    '<joint name="w" type="continuous"><parent link="base_link"/>'
    '<child link="wheel"/><axis xyz="0 1 0"/></joint>'
)


def test_no_world_link(tmp_path):
    assert urdf_has_world_link(_urdf(tmp_path, MOBILE)) is False


def test_world_link_empty(tmp_path):
    body = '<link name="world"/>' + MOBILE
    assert urdf_has_world_link(_urdf(tmp_path, body)) is True


@pytest.mark.parametrize("child", [
    '<inertial><mass value="1"/></inertial>',
    '<visual><geometry><box size="1 1 1"/></geometry></visual>',
    '<collision><geometry><box size="1 1 1"/></geometry></collision>',
])
def test_world_link_with_content_rejected(tmp_path, child):
    p = _urdf(tmp_path, f'<link name="world">{child}</link>' + MOBILE)
    with pytest.raises(WorldLinkError):
        urdf_has_world_link(p)


@pytest.mark.parametrize(("tag", "contents"), [
    ("inertial", '<mass value="1"/><inertia ixx="1" iyy="1" izz="1" ixy="0" ixz="0" iyz="0"/>'),
    ("visual", '<geometry><box size="1 1 1"/></geometry>'),
    ("collision", '<geometry><box size="1 1 1"/></geometry>'),
])
def test_robot_world_link_with_content_rejected(tmp_path, tag, contents):
    source = _urdf(tmp_path, f'<link name="world"><{tag}>{contents}</{tag}></link>')
    robot = load_model(source)
    with pytest.raises(WorldLinkError, match=rf"'world' link must be empty, found: {tag}"):
        urdf_has_world_link(robot)


def test_name_match_is_exact(tmp_path):
    # 'World' / 'world_link' are not the world link
    p = _urdf(tmp_path, LINK.format(n="World") + LINK.format(n="world_link"))
    assert urdf_has_world_link(p) is False


def test_malformed_urdf_rejected(tmp_path):
    p = tmp_path / "bad.urdf"
    p.write_text("<robot")
    with pytest.raises(WorldLinkError):
        urdf_has_world_link(p)


def _make_usd(tmp_path, root_joint_body0="</r>"):
    p = tmp_path / "r.usda"
    p.write_text(textwrap.dedent(f"""\
        #usda 1.0
        (defaultPrim = "r")
        def Xform "r"
        {{
            def Xform "base_link" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {{}}
            def Xform "wheel" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {{}}
            def Scope "Physics"
            {{
                def PhysicsFixedJoint "root_joint"
                {{
                    rel physics:body0 = {root_joint_body0}
                    rel physics:body1 = </r/base_link>
                }}
                def PhysicsRevoluteJoint "w"
                {{
                    rel physics:body0 = </r/base_link>
                    rel physics:body1 = </r/wheel>
                }}
            }}
        }}
        """))
    return p


def test_find_synthetic_root_joint(tmp_path):
    stage = Usd.Stage.Open(str(_make_usd(tmp_path)))
    assert find_synthetic_root_joint(stage).GetPath() == "/r/Physics/root_joint"


def test_real_joint_named_root_joint_is_not_synthetic(tmp_path):
    # body0 is a link, so this is a URDF joint, not the synthetic one
    stage = Usd.Stage.Open(str(_make_usd(tmp_path, "</r/base_link>")))
    assert find_synthetic_root_joint(stage) is None
    assert remove_synthetic_root_joint(stage) is False
    assert stage.GetPrimAtPath("/r/Physics/root_joint")


def test_remove_synthetic_root_joint(tmp_path):
    stage = Usd.Stage.Open(str(_make_usd(tmp_path)))
    assert remove_synthetic_root_joint(stage) is True
    assert not stage.GetPrimAtPath("/r/Physics/root_joint")
    assert stage.GetPrimAtPath("/r/Physics/w")  # real joints kept
    assert remove_synthetic_root_joint(stage) is False  # idempotent


def test_apply_removes_root_joint_when_no_world(tmp_path):
    urdf, usd = _urdf(tmp_path, MOBILE), _make_usd(tmp_path)
    assert apply_world_link_rule(urdf, usd) is True
    assert not Usd.Stage.Open(str(usd)).GetPrimAtPath("/r/Physics/root_joint")


def test_apply_keeps_joint_when_world_link_present(tmp_path):
    urdf = _urdf(tmp_path, '<link name="world"/>' + MOBILE)
    usd = _make_usd(tmp_path)
    assert apply_world_link_rule(urdf, usd) is False
    assert Usd.Stage.Open(str(usd)).GetPrimAtPath("/r/Physics/root_joint")


def test_apply_is_idempotent(tmp_path):
    urdf, usd = _urdf(tmp_path, MOBILE), _make_usd(tmp_path)
    assert apply_world_link_rule(urdf, usd) is True
    assert apply_world_link_rule(urdf, usd) is False


def test_apply_rejects_non_empty_world_link(tmp_path):
    urdf = _urdf(tmp_path, '<link name="world"><visual><geometry>'
                 '<box size="1 1 1"/></geometry></visual></link>' + MOBILE)
    with pytest.raises(WorldLinkError):
        apply_world_link_rule(urdf, _make_usd(tmp_path))


@pytest.mark.parametrize("world", [False, True])
def test_with_real_converter(tmp_path, world):
    urdf = _urdf(tmp_path, ('<link name="world"/><joint name="wj" type="fixed">'
                            '<parent link="world"/><child link="base_link"/></joint>'
                            if world else "") + MOBILE)
    out = tmp_path / "out"
    subprocess.run(["urdf_usd_converter", str(urdf), str(out)], check=True,
                   capture_output=True, text=True)
    usd = out / "r.usda"
    assert apply_world_link_rule(urdf, usd) is (not world)
    # 有 world link 時固定關節保留；沒有時已移除
    assert (find_synthetic_root_joint(Usd.Stage.Open(str(usd))) is not None) is world
    # layered output: the Physics sublayer file was actually rewritten
    assert ("root_joint" in (out / "Payload" / "Physics.usda").read_text()) is False


# 根 link 無 inertial（如 TB3 base_footprint）：converter 會以 URDF 關節名稱
# 輸出一個從根 Xform 到底座的 FixedJoint（不叫 root_joint）。
_FOOTPRINT = (
    '<link name="base_footprint"/>'
    '<joint name="base_joint" type="fixed"><parent link="base_footprint"/>'
    '<child link="base_link"/><origin xyz="0 0 0.01"/></joint>'
)


def _anchored_to_non_rigid(stage):
    """Joints that have a body target which is not a rigid body prim."""
    bad = []
    for prim in stage.Traverse():
        joint = UsdPhysics.Joint(prim)
        if not joint:
            continue
        for rel in (joint.GetBody0Rel(), joint.GetBody1Rel()):
            for t in rel.GetTargets():
                if not stage.GetPrimAtPath(t).HasAPI(UsdPhysics.RigidBodyAPI):
                    bad.append(str(prim.GetPath()))
    return bad


@pytest.mark.parametrize("world", [False, True])
def test_footprint_root_without_inertial(tmp_path, world):
    head = ('<link name="world"/><joint name="wj" type="fixed">'
            '<parent link="world"/><child link="base_footprint"/></joint>'
            if world else "")
    urdf = _urdf(tmp_path, head + _FOOTPRINT + MOBILE)
    out = tmp_path / "out"
    subprocess.run(["urdf_usd_converter", str(urdf), str(out)], check=True,
                   capture_output=True, text=True)
    usd = out / "r.usda"
    assert apply_world_link_rule(urdf, usd) is (not world)
    bad = _anchored_to_non_rigid(Usd.Stage.Open(str(usd)))
    if world:
        assert bad  # 有 world link：維持固定，行為不變
    else:
        assert bad == []
        # 底座仍是有效的浮動 articulation 根
        stage = Usd.Stage.Open(str(usd))
        roots = [p for p in stage.Traverse()
                 if p.HasAPI(UsdPhysics.ArticulationRootAPI)]
        assert len(roots) == 1
        assert roots[0].HasAPI(UsdPhysics.RigidBodyAPI)
