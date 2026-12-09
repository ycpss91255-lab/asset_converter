import re
import shutil
import xml.etree.ElementTree as ET
from pathlib import Path

import mujoco
import pytest
from pxr import Sdf, Usd, UsdGeom, UsdPhysics

from asset_converter.convert import ConvertError, convert_model, convert_urdf


FIXTURES = Path(__file__).resolve().parents[1] / "fixtures"
INERTIAL = """<inertial><mass value="1"/>
  <inertia ixx="0.01" iyy="0.01" izz="0.01" ixy="0" ixz="0" iyz="0"/>
</inertial>"""
MESH = '<mesh filename="cavity.obj"/>'

# With --runxfail these controls expose the negative tests' DID NOT RAISE.
# A bad output assertion or a backend error must still fail the normal suite.
GUARD_STATES = [
    pytest.param(False, id="guard_enabled"),
    pytest.param(True, id="guard_removed", marks=pytest.mark.xfail(
        strict=True, raises=pytest.fail.Exception,
        reason="the published collision passes through the disabled rejection guard",
    )),
]


def _collision(name, shape=MESH, xyz="0 0 0"):
    return (f'<collision name="{name}"><origin xyz="{xyz}"/>'
            f'<geometry>{shape}</geometry></collision>')


def _urdf(tmp_path, collisions, *, anchored=False, other=""):
    shutil.copyfile(FIXTURES / "cavity.obj", tmp_path / "cavity.obj")
    anchor = """<link name="world"/><joint name="anchor" type="fixed">
        <parent link="world"/><child link="tray"/></joint>""" if anchored else ""
    path = tmp_path / "channel.urdf"
    path.write_text(f'<robot name="channel">{anchor}<link name="tray">{INERTIAL}'
                    f'{collisions}</link>{other}</robot>')
    return path


def _contact(tmp_path, tables):
    path = tmp_path / "contact.toml"
    path.write_text('schema_version = "1.0"\n' + tables)
    return path


def _link_setting(tmp_path, value):
    return _contact(tmp_path, f'[collision.link.tray]\napproximation = "{value}"\n')


def _usd_token(mesh, output):
    assert mesh.HasAPI(UsdPhysics.MeshCollisionAPI)
    attr = UsdPhysics.MeshCollisionAPI(mesh).GetApproximationAttr()
    assert attr.GetTypeName() == Sdf.ValueTypeNames.Token
    spec = attr.GetPropertyStack()[0]
    assert Path(spec.layer.realPath) == output.parent / "Payload" / "Physics.usda"
    assert spec.default == attr.Get()
    # GetAppliedSchemas() alone omits schemas unregistered with usd-core.
    for prim_spec in mesh.GetPrimStack():
        if prim_spec.HasInfo("apiSchemas"):
            assert "Physx" not in str(prim_spec.GetInfo("apiSchemas"))
    assert not any(prop.GetName().startswith("physx") for prop in mesh.GetAuthoredProperties())
    return attr.Get()


def test_usd_mesh_tokens_respect_default_link_and_collision_precedence(tmp_path):
    # Identical mesh sources at different positions make collateral edits visible.
    tray = (_collision("left", xyz="-1 0 0") + _collision("right", xyz="1 0 0")
            + f"<visual><geometry>{MESH}</geometry></visual>")
    other = (f'<link name="other">{INERTIAL}{_collision("center")}</link>'
             '<joint name="mount" type="fixed"><parent link="tray"/><child link="other"/>'
             '<origin xyz="3 0 0"/></joint>')
    urdf = _urdf(tmp_path, tray, other=other)
    config = _contact(tmp_path, """
        [collision.default]
        approximation = "convex_decomposition"
        [collision.link.tray]
        approximation = "convex_hull"
        [collision.link.tray.collision.left]
        approximation = "convex_decomposition"
    """)
    for folder, contact, expected in (
        ("baseline", None, ["convexHull", "convexHull", "convexHull"]),
        ("configured", config, ["convexDecomposition", "convexHull", "convexDecomposition"]),
    ):
        output = convert_urdf(urdf, tmp_path / folder, contact=contact)
        stage = Usd.Stage.Open(str(output))
        meshes = [p for p in stage.Traverse() if p.IsA(UsdGeom.Mesh)]
        visual, = [p for p in meshes if not p.HasAPI(UsdPhysics.CollisionAPI)]
        assert not visual.HasAPI(UsdPhysics.MeshCollisionAPI)
        assert not visual.HasAttribute("physics:approximation")
        colliders = [p for p in meshes if p.HasAPI(UsdPhysics.CollisionAPI)]
        bounds = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.guide])
        colliders.sort(key=lambda p: bounds.ComputeWorldBound(p).ComputeCentroid()[0])
        assert [_usd_token(p, output) for p in colliders] == expected


@pytest.mark.parametrize("anchored", [False, True], ids=["floating-base", "moving-child"])
@pytest.mark.parametrize("guard_removed", GUARD_STATES)
def test_usd_dynamic_mesh_rejects_none(tmp_path, anchored, monkeypatch, guard_removed):
    if anchored:
        # A world anchor fixes the base only. The child still moves on its joint.
        moving = (f'<link name="arm">{INERTIAL}{_collision("cavity")}</link>'
                  '<joint name="hinge" type="continuous"><parent link="tray"/>'
                  '<child link="arm"/><axis xyz="0 1 0"/></joint>')
        urdf = _urdf(tmp_path, "", anchored=True, other=moving)
        link = "arm"
    else:
        urdf = _urdf(tmp_path, _collision("cavity"))
        link = "tray"
    config = _contact(tmp_path, f'[collision.link.{link}]\napproximation = "none"\n')
    if guard_removed:
        from asset_converter import collision_usd

        # Hide the owner only from the approximation check. The USD body stays dynamic.
        monkeypatch.setattr(collision_usd, "_owner_link", lambda prim: None)
    with pytest.raises(ConvertError, match=rf"{link}/cavity: approximation 'none'"):
        output = convert_urdf(urdf, tmp_path / "out", contact=config)
        stage = Usd.Stage.Open(str(output))
        mesh, = [p for p in stage.Traverse() if p.IsA(UsdGeom.Mesh)
                 and p.HasAPI(UsdPhysics.CollisionAPI)]
        assert _usd_token(mesh, output) == "none"
        owner = mesh.GetParent()
        while owner and not owner.HasAPI(UsdPhysics.RigidBodyAPI):
            owner = owner.GetParent()
        assert owner and (owner.GetDisplayName() or owner.GetName()) == link
        body = UsdPhysics.RigidBodyAPI(owner)
        assert body.GetRigidBodyEnabledAttr().Get()
        assert not body.GetKinematicEnabledAttr().Get()
    assert not (tmp_path / "out").exists()


@pytest.mark.parametrize("body_state", ["static", "kinematic"])
def test_usd_none_on_static_or_kinematic_mesh_is_idempotent(tmp_path, monkeypatch, body_state):
    from asset_converter.backends.isaac import model as isaac

    urdf = _urdf(tmp_path, _collision("cavity"))
    seed = convert_urdf(urdf, tmp_path / "seed")
    stage = Usd.Stage.Open(str(seed))
    body, = [UsdPhysics.RigidBodyAPI(p) for p in stage.Traverse()
             if p.HasAPI(UsdPhysics.RigidBodyAPI)]
    if body_state == "kinematic":
        body.CreateKinematicEnabledAttr(True)
    else:
        body.CreateRigidBodyEnabledAttr(False)
    stage.GetRootLayer().Save()

    # URDF has no standard kinematic flag. Supply the layered USD as upstream
    # output, then run the real post-processing twice on the same opinions.
    def import_seed(urdf, directory, packages):
        shutil.copytree(seed.parent, directory, dirs_exist_ok=True)
        return directory / seed.name

    monkeypatch.setattr(isaac, "_convert_asset", import_seed)
    monkeypatch.setattr(isaac, "_convert_with_new_registry", import_seed)
    config = _link_setting(tmp_path, "none")
    opinions = []
    for folder in ("first", "second"):
        seed = convert_urdf(urdf, tmp_path / folder, contact=config, strict=True)
        stage = Usd.Stage.Open(str(seed))
        mesh, = [p for p in stage.Traverse() if p.IsA(UsdGeom.Mesh)]
        assert _usd_token(mesh, seed) == "none"
        opinions.append((seed.parent / "Payload" / "Physics.usda").read_bytes())
    assert opinions[0] == opinions[1]


def test_isaac_reports_only_concave_meshes_with_effective_convex_hull(tmp_path, capsys):
    shutil.copyfile(FIXTURES / "simready" / "base_visual.obj", tmp_path / "cube.obj")
    urdf = _urdf(tmp_path, _collision("channel") + _collision("decomposed", xyz="1 0 0")
                 + _collision("cube", '<mesh filename="cube.obj"/>', xyz="2 0 0"))
    config = _contact(tmp_path, """
        [collision.link.tray]
        approximation = "convex_hull"
        [collision.link.tray.collision.decomposed]
        approximation = "convex_decomposition"
    """)
    convert_urdf(urdf, tmp_path / "out", contact=config)
    losses = [line.partition(" reason=")[0] for line in capsys.readouterr().err.splitlines()
              if line.startswith("conversion-loss:")]
    assert losses == ["conversion-loss: target=isaac status=approximated "
                      "field=collision/tray/channel.approximation value=convex_hull"]


def test_usd_primitive_warns_and_skips_mesh_approximation(tmp_path, capfd, caplog, recwarn):
    urdf = _urdf(tmp_path, _collision("floor", '<box size="1 1 0.1"/>'))
    output = convert_urdf(urdf, tmp_path / "out",
                          contact=_link_setting(tmp_path, "convex_decomposition"))
    stage = Usd.Stage.Open(str(output))
    cube, = [p for p in stage.Traverse() if p.IsA(UsdGeom.Cube)]
    assert not cube.HasAPI(UsdPhysics.MeshCollisionAPI)
    assert not cube.HasAttribute("physics:approximation")
    diagnostics = "\n".join([capfd.readouterr().err, caplog.text,
                             *(str(w.message) for w in recwarn)])
    assert re.search(r"approxima|convex_decomposition", diagnostics, re.I)
    assert re.search(r"box|cube|primitive|non.mesh|only.*mesh", diagnostics, re.I)


@pytest.mark.parametrize(("section", "value", "invalid"), [
    ("collision.default", "sdf", "sdf"),
    ("collision.default", "misspelled", "misspelled"),
    ("collision.link.unknown_link", "convex_hull", "unknown_link"),
])
def test_invalid_approximation_setting_identifies_bad_input(tmp_path, section, value, invalid):
    urdf = _urdf(tmp_path, _collision("cavity"))
    config = _contact(tmp_path, f'[{section}]\napproximation = "{value}"\n')
    with pytest.raises(ValueError, match=invalid):
        convert_urdf(urdf, tmp_path / "out", contact=config)
    assert not (tmp_path / "out").exists()


def _loss_reason(stderr, target, value):
    line, = [line for line in stderr.splitlines()
             if line.startswith(f"conversion-loss: target={target} ")
             and f" value={value} " in line and ".approximation " in line]
    fields, reason = line.split(" reason=", 1)
    assert re.search(r"field=\S*/\S*(tray|cavity)\S*\.approximation ", fields)
    if target == "mujoco":
        assert " status=unsupported " in fields
    else:
        assert " status=unsupported " in fields or " status=approximated " in fields
    assert reason.strip()
    return reason.lower()


@pytest.mark.parametrize("value", ["convex_decomposition", "none"])
@pytest.mark.parametrize("guard_removed", GUARD_STATES)
def test_mujoco_single_mesh_rejects_non_hull_and_reports_loss(
    tmp_path, value, capsys, monkeypatch, guard_removed,
):
    from asset_converter.backends.mujoco import convert_urdf as convert_mjcf
    from asset_converter.backends.mujoco import model as backend

    # A primitive on a different link does not decompose the tray mesh.
    other = (f'<link name="foot">{INERTIAL}'
             + _collision("pad", '<box size="0.1 0.1 0.1"/>')
             + '</link><joint name="mount" type="fixed"><parent link="tray"/>'
               '<child link="foot"/></joint>')
    urdf = _urdf(tmp_path, _collision("cavity"), anchored=True, other=other)
    rejection = f"MuJoCo requires pre-decomposed convex collisions for tray/cavity={value}"
    if guard_removed:
        report_losses = backend.report_collision_losses

        def report_without_rejection(*args, **kwargs):
            try:
                report_losses(*args, **kwargs)
            except ConvertError as exc:
                if str(exc) != rejection:
                    raise

        monkeypatch.setattr(backend, "report_collision_losses", report_without_rejection)
    with pytest.raises(ConvertError, match=re.escape(rejection)):
        output = convert_mjcf(urdf, tmp_path / "out", contact=_link_setting(tmp_path, value))
        model = mujoco.MjModel.from_xml_path(str(output))
        # The requested tray collision was published as a single colliding mesh.
        tray = model.body("tray").id
        mesh, = [g for g in range(model.ngeom) if model.geom_bodyid[g] == tray]
        assert model.geom_type[mesh] == mujoco.mjtGeom.mjGEOM_MESH
        assert model.geom_contype[mesh] or model.geom_conaffinity[mesh]
    _loss_reason(capsys.readouterr().err, "mujoco", value)
    assert not (tmp_path / "out" / "channel.xml").exists()


def test_mujoco_predecomposed_convex_mesh_collisions_pass(tmp_path):
    from asset_converter.backends.mujoco import convert_urdf as convert_mjcf

    shutil.copyfile(FIXTURES / "simready" / "base_visual.obj", tmp_path / "cube.obj")
    cube = '<mesh filename="cube.obj"/>'
    urdf = _urdf(tmp_path, _collision("left", cube) + _collision("right", cube, "0.2 0 0"),
                 anchored=True)
    output = convert_mjcf(urdf, tmp_path / "out",
                          contact=_link_setting(tmp_path, "convex_decomposition"), strict=True)
    model = mujoco.MjModel.from_xml_path(str(output))
    assert list(model.geom_type) == [mujoco.mjtGeom.mjGEOM_MESH] * 2


@pytest.mark.parametrize(("representation", "value", "rest_z"), [
    ("single-mesh", "convex_hull", 0.15),
    ("three-boxes", "convex_decomposition", 0.07),
])
def test_mujoco_ball_resting_height_in_cavity(tmp_path, representation, value, rest_z):
    from asset_converter.backends.mujoco import convert_urdf as convert_mjcf

    if representation == "single-mesh":
        collisions = _collision("cavity")
    else:
        wall = '<box size="0.02 0.2 0.08"/>'
        collisions = (_collision("floor", '<box size="0.4 0.2 0.02"/>', "0 0 0.01")
                      + _collision("left", wall, "-0.19 0 0.06")
                      + _collision("right", wall, "0.19 0 0.06"))
    urdf = _urdf(tmp_path, collisions, anchored=True)
    output = convert_mjcf(urdf, tmp_path / "out", contact=_link_setting(tmp_path, value))
    # Keep the converted colliders and relative mesh paths. The converter
    # disables inertia inference, so the added probe has explicit inertia.
    scene = ET.parse(output)
    scene.find("worldbody").append(ET.fromstring("""
        <body name="ball" pos="0 0 0.5">
          <freejoint/>
          <inertial pos="0 0 0" mass="0.1" diaginertia="0.0001 0.0001 0.0001"/>
          <geom type="sphere" size="0.05"/>
        </body>
    """))
    experiment = output.with_name("drop.xml")
    scene.write(experiment)
    model = mujoco.MjModel.from_xml_path(str(experiment))
    data = mujoco.MjData(model)
    mujoco.mj_step(model, data, nstep=1000)
    assert data.ncon > 0
    assert data.body("ball").xpos[2] == pytest.approx(rest_z, abs=0.003)


@pytest.mark.skipif(shutil.which("gz") is None, reason="gz is missing from PATH")
@pytest.mark.parametrize("value", [None, "convex_hull", "none", "convex_decomposition"],
                         ids=["implicit-hull", "explicit-hull", "none", "decomposition"])
def test_gazebo_mesh_reports_engine_collision_behavior(tmp_path, value, capsys):
    urdf = _urdf(tmp_path, _collision("cavity"))
    config = _link_setting(tmp_path, value) if value else None
    output = convert_model("gazebo", urdf, tmp_path / "out", contact=config)
    assert ET.parse(output).find(".//collision/geometry/mesh/uri") is not None
    reason = _loss_reason(capsys.readouterr().err, "gazebo", value or "convex_hull")
    if value in (None, "convex_hull"):
        assert "concav" in reason
    else:
        assert re.search(r"engine|default|dart", reason)
