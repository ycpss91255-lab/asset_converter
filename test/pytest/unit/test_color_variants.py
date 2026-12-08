"""Isaac color variants, exercised through the published layered USD."""

import re
import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest
from pxr import Usd, UsdGeom, UsdPhysics, UsdShade

from asset_converter.cli import main
from asset_converter.contact_usd import apply_contact
from asset_converter.convert import ConvertError, convert_model
from asset_converter.world_link import apply_world_link_rule


_INERTIAL = (
    '<inertial><mass value="1"/>'
    '<inertia ixx="1" ixy="0" ixz="0" iyy="1" iyz="0" izz="1"/></inertial>'
)
_URDF = f"""<robot name="pallet">
  <material name="green"><color rgba="0 1 0 1"/></material>
  <material name="enamel"><color rgba="1 1 1 1"/></material>
  <link name="deck">{_INERTIAL}
    <visual><geometry><box size="1 1 0.1"/></geometry><material name="green"/></visual>
    <collision><geometry><box size="0.9 0.9 0.08"/></geometry></collision>
  </link>
  <link name="marker">{_INERTIAL}
    <visual><geometry><sphere radius="0.1"/></geometry><material name="enamel"/></visual>
  </link>
  <joint name="mount" type="fixed"><parent link="deck"/><child link="marker"/></joint>
</robot>"""

_VARIANTS = """\
schema_version = "1.0"
[[variant_set]]
name = "color"
default = "wood"

[[variant_set.variant]]
name = "blue"
bindings = [
    {link = "deck", material = {diffuse_rgb = [0, 0, 1]}},
    {link = "marker", material = {diffuse_rgb = [1, 0, 0]}},
]

[[variant_set.variant]]
name = "wood"
bindings = [{link = "deck", material = {diffuse_rgb = [0.5, 0.25, 0.125]}}]

[[variant_set.variant]]
name = "white"
bindings = [{link = "deck", material = "enamel"}]
"""


@pytest.fixture
def pallet(tmp_path):
    urdf = tmp_path / "pallet.urdf"
    urdf.write_text(_URDF)
    variants = tmp_path / "config" / "variants.toml"
    variants.parent.mkdir()
    variants.write_text(_VARIANTS)
    return urdf, variants


def _cli(urdf, out, variants=None, *, target="isaac"):
    args = ["model", str(urdf), "--target", target, "-o", str(out)]
    if variants is not None:
        args.extend(["--variants", str(variants)])
    return main(args)


def _geometry(stage, shape, *, collision=False):
    matches = [
        prim for prim in stage.Traverse()
        if prim.IsA(shape) and prim.HasAPI(UsdPhysics.CollisionAPI) == collision
    ]
    assert len(matches) == 1, matches
    return matches[0]


def _visual_material(stage, shape):
    prim = _geometry(stage, shape)
    material, _ = UsdShade.MaterialBindingAPI(prim).ComputeBoundMaterial()
    assert material, prim.GetPath()
    shader, _, _ = material.ComputeSurfaceSource()
    assert shader and shader.GetIdAttr().Get() == "UsdPreviewSurface"
    # The upstream material library connects diffuseColor to an interface input.
    source, = shader.GetInput("diffuseColor").GetValueProducingAttributes()
    return material.GetPath(), tuple(source.Get())


def test_switch_color_changes_bound_visual_materials(pallet, tmp_path):
    urdf, variants = pallet
    out = tmp_path / "out"
    assert _cli(urdf, out, variants) == 0
    stage = Usd.Stage.Open(str(out / "pallet.usda"))
    color = stage.GetDefaultPrim().GetVariantSets().GetVariantSet("color")
    assert set(color.GetVariantNames()) == {"wood", "blue", "white"}
    assert color.GetVariantSelection() == "wood"

    stage.SetEditTarget(stage.GetSessionLayer())
    deck_materials = set()
    for name, rgb, marker_rgb in [
        ("wood", (0.5, 0.25, 0.125), (1, 1, 1)),
        ("blue", (0, 0, 1), (1, 0, 0)),
        ("white", (1, 1, 1), (1, 1, 1)),
    ]:
        assert color.SetVariantSelection(name)
        path, diffuse = _visual_material(stage, UsdGeom.Cube)
        assert diffuse == pytest.approx(rgb), name
        deck_materials.add(path)
        marker_path, marker_diffuse = _visual_material(stage, UsdGeom.Sphere)
        assert marker_diffuse == pytest.approx(marker_rgb), name
        if name == "white":
            assert path == marker_path  # both refer to the URDF material "enamel"
    assert len(deck_materials) == 3


def test_variant_references_unbound_urdf_material_from_library(pallet, tmp_path):
    urdf, variants = pallet
    robot = ET.parse(urdf)
    robot.find(".//link[@name='marker']/visual/material").set("name", "green")
    robot.write(urdf)

    out = tmp_path / "out"
    assert _cli(urdf, out, variants) == 0
    stage = Usd.Stage.Open(str(out / "pallet.usda"))
    root = stage.GetDefaultPrim()
    stage.SetEditTarget(stage.GetSessionLayer())
    assert root.GetVariantSets().GetVariantSet("color").SetVariantSelection("white")
    path, diffuse = _visual_material(stage, UsdGeom.Cube)
    assert path.GetParentPath() == root.GetPath().AppendChild("ColorMaterials")
    assert diffuse == pytest.approx((1, 1, 1))
    references = stage.GetPrimAtPath(path).GetMetadata("references")
    assert references
    reference, = references.GetAppliedItems()
    assert Path(reference.assetPath) == Path("Payload/MaterialsLibrary.usdc")
    library = Usd.Stage.Open(str(out / reference.assetPath))
    source = library.GetPrimAtPath(reference.primPath)
    assert source.IsA(UsdShade.Material)
    assert (source.GetDisplayName() or source.GetName()) == "enamel"


def _output_bytes(out):
    return {p.relative_to(out): p.read_bytes() for p in out.rglob("*") if p.is_file()}


def _preserved_bindings(usd):
    stage = Usd.Stage.Open(str(usd))
    marker = _visual_material(stage, UsdGeom.Sphere)
    box = _geometry(stage, UsdGeom.Cube, collision=True)
    bindings = UsdShade.MaterialBindingAPI(box)
    visual, _ = bindings.ComputeBoundMaterial()
    physics, _ = bindings.ComputeBoundMaterial("physics")
    assert physics
    return marker, visual.GetPath() if visual else None, physics.GetPath()


def test_optional_variants_preserve_legacy_bytes_and_existing_bindings(pallet, tmp_path):
    urdf, variants = pallet
    legacy = tmp_path / "legacy"
    # Reproduce the pre-variants path independently. This fixed joint has no drive.
    subprocess.run(["urdf_usd_converter", str(urdf), str(legacy)], check=True)
    apply_world_link_rule(urdf, legacy / "pallet.usda")
    apply_contact(legacy / "pallet.usda")

    out = tmp_path / "out"
    usd = out / "pallet.usda"
    assert _cli(urdf, out) == 0  # config/variants.toml exists but is opt-in
    assert _output_bytes(out) == _output_bytes(legacy)
    original = _preserved_bindings(usd)
    for _ in range(2):
        assert _cli(urdf, out, variants) == 0
        assert _preserved_bindings(usd) == original


@pytest.mark.parametrize(("old", "new", "problem"), [
    pytest.param('link = "deck"', 'link = "ghost"', "ghost", id="unknown-link"),
    pytest.param('material = "enamel"', 'material = "missing_paint"', "missing_paint",
                 id="unknown-material"),
    pytest.param('name = "white"', 'name = "blue"', "blue", id="duplicate-variant"),
    pytest.param('default = "wood"', '', "default", id="missing-default"),
    pytest.param('default = "wood"', 'default = "absent"', "absent", id="undefined-default"),
])
def test_invalid_variants_report_conversion_error(pallet, tmp_path, capsys, old, new, problem):
    urdf, variants = pallet
    variants.write_text(_VARIANTS.replace(old, new, 1))
    out = tmp_path / "out"
    assert _cli(urdf, out, variants) == 1
    assert problem in capsys.readouterr().err
    with pytest.raises(ConvertError, match=problem):
        convert_model("isaac", urdf, out, variants=variants)
    assert not out.exists()


@pytest.mark.parametrize("target", ["mujoco", "gazebo"])
def test_variants_require_isaac_target(pallet, tmp_path, capsys, target):
    urdf, variants = pallet
    assert _cli(urdf, tmp_path / "out", variants, target=target) == 1
    assert "--variants requires --target isaac" in capsys.readouterr().err


@pytest.mark.parametrize(("rgb", "problem"), [
    pytest.param("[-0.1, 0, 1]", r"\[0, 1\]", id="below-zero"),
    pytest.param("[0, 0, 1.1]", r"\[0, 1\]", id="above-one"),
    pytest.param("[0, 1]", r"\b(?:3|three)\b", id="too-few-components"),
    pytest.param("[0, 0, 1, 1]", r"\b(?:3|three)\b", id="too-many-components"),
])
def test_invalid_diffuse_rgb_reports_constraint(pallet, tmp_path, capsys, rgb, problem):
    urdf, variants = pallet
    variants.write_text(_VARIANTS.replace("[0, 0, 1]", rgb, 1))
    assert _cli(urdf, tmp_path / "out", variants) == 1
    err = capsys.readouterr().err
    assert any("diffuse_rgb" in line and re.search(problem, line) for line in err.splitlines()), err


def test_variants_report_toml_syntax_error(pallet, tmp_path, capsys):
    urdf, variants = pallet
    variants.write_text("schema_version = ]\n")
    assert _cli(urdf, tmp_path / "out", variants) == 1
    err = capsys.readouterr().err
    assert str(variants) in err
    assert "Invalid value" in err and "line 1" in err


def test_variants_report_unsupported_schema_version(pallet, tmp_path, capsys):
    urdf, variants = pallet
    variants.write_text(_VARIANTS.replace('schema_version = "1.0"', 'schema_version = "2.0"'))
    assert _cli(urdf, tmp_path / "out", variants) == 1
    assert "schema_version must be '1.0'" in capsys.readouterr().err


def test_variants_reject_binding_to_collision_only_link(pallet, tmp_path, capsys):
    urdf, variants = pallet
    robot = ET.parse(urdf)
    deck = robot.find(".//link[@name='deck']")
    deck.remove(deck.find("visual"))
    robot.write(urdf)
    assert _cli(urdf, tmp_path / "out", variants) == 1
    assert "link 'deck' has no visual geometry" in capsys.readouterr().err
