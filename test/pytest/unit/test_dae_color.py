"""DAE visual color survives URDF -> USD (#73).

urdf-usd-converter 0.4.0 imports COLLADA ``.dae`` visuals and keeps the
material diffuse color, so no post-processing is needed; these tests pin that
behaviour (and that ``.dae`` is never downgraded to STL on the way).
"""

import shutil
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest
from pxr import Gf, Usd, UsdGeom, UsdShade, UsdUtils

from asset_converter.convert import convert_urdf

FIXTURES = Path(__file__).resolve().parent.parent / "fixtures" / "dae"
_DAE_NS = {"c": "http://www.collada.org/2005/11/COLLADASchema"}


def _srgb_to_linear(c):
    return c / 12.92 if c <= 0.04045 else ((c + 0.055) / 1.055) ** 2.4


def _dae_diffuse_srgb(dae_path):
    """Authored sRGB diffuse (r, g, b) of the first effect in a .dae."""
    root = ET.parse(dae_path).getroot()
    color = root.find(".//c:effect//c:diffuse/c:color", _DAE_NS)
    return tuple(float(v) for v in color.text.split()[:3])


def _expected_linear(dae_path):
    """The converter stores diffuse linear; derive it from the fixture itself."""
    return Gf.Vec3d(*(_srgb_to_linear(c) for c in _dae_diffuse_srgb(dae_path)))


def _stl_asset_refs(usd_path):
    """``.stl`` files in the output tree, plus ``.stl`` asset references in any layer."""
    refs = [f for f in Path(usd_path).parent.rglob("*") if f.suffix.lower() == ".stl"]
    layers, assets, unresolved = UsdUtils.ComputeAllDependencies(str(usd_path))
    for dep in [*assets, *unresolved]:
        if str(dep).lower().endswith(".stl"):
            refs.append(dep)
    for layer in layers:
        refs += [
            p for p in layer.GetCompositionAssetDependencies() if p.lower().endswith(".stl")
        ]
    return refs


def _visual_mesh(usd_path):
    stage = Usd.Stage.Open(str(usd_path))
    meshes = [p for p in stage.Traverse() if p.IsA(UsdGeom.Mesh)]
    assert len(meshes) == 1
    return stage, meshes[0]


def _bound_material(mesh):
    material = UsdShade.MaterialBindingAPI(mesh).ComputeBoundMaterial()[0]
    assert material, "visual mesh has no bound material"
    return material


def _diffuse(material):
    # inputs live in a referenced (instanceable) library: read via the
    # PreviewSurface diffuseColor connection, as a consumer would.
    surface = UsdShade.Shader(material.GetPrim().GetChild("PreviewSurface"))
    if not surface:
        # instance proxy: reach through the material's instance proxies
        for p in Usd.PrimRange(material.GetPrim(), Usd.TraverseInstanceProxies()):
            if p.GetName() == "PreviewSurface":
                surface = UsdShade.Shader(p)
    source, name, _ = UsdShade.ConnectableAPI.GetConnectedSource(
        surface.GetInput("diffuseColor")
    )
    return source.GetInput(name).Get()


@pytest.fixture
def dae_urdf(tmp_path):
    shutil.copytree(FIXTURES, tmp_path / "src")
    return tmp_path / "src" / "dae_color.urdf"


def test_dae_diffuse_color_reaches_usd(dae_urdf, tmp_path):
    out = convert_urdf(dae_urdf, tmp_path / "out")
    _, mesh = _visual_mesh(out)
    assert mesh.GetName() == "red_cube"
    color = _diffuse(_bound_material(mesh))
    assert Gf.IsClose(Gf.Vec3d(*color), _expected_linear(FIXTURES / "red_cube.dae"), 1e-4)


def test_expected_color_is_read_from_dae_fixture(tmp_path):
    # the expectation follows the .dae file, not a hard-coded constant
    dae = tmp_path / "c.dae"
    shutil.copy(FIXTURES / "red_cube.dae", dae)
    dae.write_text(dae.read_text().replace("0.8 0.1 0.1 1", "0.2 0.4 0.6 1"))
    assert _expected_linear(dae) == Gf.Vec3d(
        _srgb_to_linear(0.2), _srgb_to_linear(0.4), _srgb_to_linear(0.6)
    )


def test_dae_not_downgraded_to_stl(dae_urdf, tmp_path):
    out = convert_urdf(dae_urdf, tmp_path / "out")
    assert _stl_asset_refs(out) == []


def test_stl_check_detects_stl_reference(tmp_path):
    # negative case: the assertion above must go red on a real .stl reference
    layer = tmp_path / "bad.usda"
    layer.write_text(
        '#usda 1.0\ndef Xform "m" (references = @./meshes/part.stl@)\n{\n}\n'
    )
    assert _stl_asset_refs(layer) != []


def test_stl_check_ignores_stl_in_names(tmp_path):
    # no false positive when a name merely contains "stl"
    layer = tmp_path / "ok.usda"
    layer.write_text('#usda 1.0\ndef Xform "castle_stl_arm"\n{\n}\n')
    assert _stl_asset_refs(layer) == []


def test_package_uri_keeps_dae_and_color(tmp_path):
    pkg = tmp_path / "pkgs" / "robot_description"
    (pkg / "meshes").mkdir(parents=True)
    shutil.copy(FIXTURES / "red_cube.dae", pkg / "meshes" / "red_cube.dae")
    src = tmp_path / "src"
    src.mkdir()
    urdf = src / "r.urdf"
    urdf.write_text(
        (FIXTURES / "dae_color.urdf")
        .read_text()
        .replace("red_cube.dae", "package://robot_description/meshes/red_cube.dae")
    )
    out = convert_urdf(urdf, tmp_path / "out", {"robot_description": pkg})
    _, mesh = _visual_mesh(out)
    color = _diffuse(_bound_material(mesh))
    assert Gf.IsClose(Gf.Vec3d(*color), _expected_linear(FIXTURES / "red_cube.dae"), 1e-4)
