import shutil
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

from asset_converter.convert import ConvertError, convert_model


pytestmark = pytest.mark.skipif(shutil.which("gz") is None, reason="gz is missing from PATH")


def _add_meshes(urdf, **uris):
    tree = ET.parse(urdf)
    link = tree.find("link[@name='base']")
    for role, uri in uris.items():
        geometry = ET.SubElement(ET.SubElement(link, role, name=f"{role}_mesh"), "geometry")
        ET.SubElement(geometry, "mesh", filename=uri)
    tree.write(urdf)


def _bundled_path(base, reference, meshes):
    assert reference and "://" not in reference and not Path(reference).is_absolute(), reference
    path = (base / reference).resolve()
    assert path.is_relative_to(meshes.resolve()) and path.is_file(), path
    return path


@pytest.mark.parametrize("collision_source", ["package", "absolute", "relative", "file"])
def test_visual_and_collision_keep_distinct_same_name_meshes(gazebo_model, tmp_path, collision_source):
    package = tmp_path / "description"
    solid = (
        "solid cover\nfacet normal 0 0 1\nouter loop\n"
        "vertex 0 0 0\nvertex 1 0 0\nvertex 0 1 0\n"
        "endloop\nendfacet\nendsolid cover\n"
    )
    visual = package / "visual" / "cover.stl"
    collision = package / "collision" / "cover.stl"
    visual.parent.mkdir(parents=True)
    collision.parent.mkdir()
    visual.write_text(solid)
    collision.write_text(solid.replace("vertex 1", "vertex 2"))
    collision_uri = {
        "package": "package://parts/collision/cover.stl",
        "absolute": str(collision),
        "relative": str(collision.relative_to(gazebo_model.parent)),
        "file": collision.as_uri(),
    }[collision_source]
    _add_meshes(gazebo_model, visual="package://parts/visual/cover.stl", collision=collision_uri)
    expected = {"visual": visual.read_bytes(), "collision": collision.read_bytes()}
    product = convert_model("gazebo", gazebo_model, tmp_path / "out", packages={"parts": package})

    package.rename(tmp_path / "unavailable")
    model_dir = product.parent.rename(tmp_path / "relocated")
    root = ET.parse(model_dir / product.name)
    for role, contents in expected.items():
        uri, = root.findall(f".//{role}/geometry/mesh/uri")
        copied = _bundled_path(model_dir, uri.text, model_dir / "meshes")
        assert copied.read_bytes() == contents


@pytest.fixture
def textured_obj(gazebo_model, tmp_path):
    package = tmp_path / "description"
    material = package / "materials" / "paint.mtl"
    texture = material.parent / "textures" / "red.ppm"
    texture.parent.mkdir(parents=True)
    texture.write_bytes(b"P6\n1 1\n255\n\xff\x00\x00")
    material.write_text("newmtl paint\nmap_Kd textures/red.ppm\n")
    mesh = package / "cover.obj"
    mesh.write_text("mtllib materials/paint.mtl\nv 0 0 0\nv 1 0 0\nv 0 1 0\nusemtl paint\nf 1 2 3\n")
    _add_meshes(gazebo_model, visual="package://parts/cover.obj")
    return {"mesh": mesh, "material": material, "texture": texture}


def _reference(path, directive):
    references = [line.split(maxsplit=1)[1] for line in path.read_text().splitlines()
                  if line.split()[:1] == [directive]]
    reference, = references
    return reference


def test_obj_material_and_texture_resolve_after_relocation(gazebo_model, tmp_path, textured_obj):
    package = textured_obj["mesh"].parent
    pixels = textured_obj["texture"].read_bytes()
    product = convert_model("gazebo", gazebo_model, tmp_path / "out", packages={"parts": package})
    package.rename(tmp_path / "unavailable")
    model_dir = product.parent.rename(tmp_path / "relocated")

    uri, = ET.parse(model_dir / product.name).findall(".//visual/geometry/mesh/uri")
    meshes = model_dir / "meshes"
    obj = _bundled_path(model_dir, uri.text, meshes)
    mtl = _bundled_path(obj.parent, _reference(obj, "mtllib"), meshes)
    texture = _bundled_path(mtl.parent, _reference(mtl, "map_Kd"), meshes)
    assert texture.read_bytes() == pixels


@pytest.mark.parametrize("missing", ["mesh", "material", "texture"])
def test_missing_mesh_or_dependency_raises_convert_error(gazebo_model, tmp_path, textured_obj, missing):
    package = textured_obj["mesh"].parent
    textured_obj[missing].rename(tmp_path / "unavailable")
    with pytest.raises(ConvertError):
        convert_model("gazebo", gazebo_model, tmp_path / "out", packages={"parts": package})
