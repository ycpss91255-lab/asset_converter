"""DAE visual color survives URDF -> USD (#73).

urdf-usd-converter 0.4.0 imports COLLADA ``.dae`` visuals and keeps the
material diffuse color, so no post-processing is needed; these tests pin that
behaviour (and that ``.dae`` is never downgraded to STL on the way).
"""

import shutil
from pathlib import Path

import pytest
from pxr import Gf, Usd, UsdGeom, UsdShade

from asset_converter.convert import convert_urdf

FIXTURES = Path(__file__).resolve().parent.parent / "fixtures" / "dae"
# red_cube.dae diffuse is sRGB (0.8, 0.1, 0.1); the converter stores it linear.
LINEAR_RED = Gf.Vec3f(0.6038274, 0.0100228, 0.0100228)


def _srgb_to_linear(c):
    return c / 12.92 if c <= 0.04045 else ((c + 0.055) / 1.055) ** 2.4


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
    assert Gf.IsClose(Gf.Vec3d(*color), Gf.Vec3d(*LINEAR_RED), 1e-4)


def test_linear_red_matches_dae_srgb_diffuse():
    # guards the LINEAR_RED constant against the DAE's authored 0.8 0.1 0.1
    assert _srgb_to_linear(0.8) == pytest.approx(LINEAR_RED[0], abs=1e-4)
    assert _srgb_to_linear(0.1) == pytest.approx(LINEAR_RED[1], abs=1e-4)


def test_dae_not_downgraded_to_stl(dae_urdf, tmp_path):
    out = convert_urdf(dae_urdf, tmp_path / "out")
    for f in out.parent.rglob("*"):
        assert f.suffix.lower() != ".stl"
    assert "stl" not in out.read_text().lower()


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
    assert Gf.IsClose(Gf.Vec3d(*color), Gf.Vec3d(*LINEAR_RED), 1e-4)
