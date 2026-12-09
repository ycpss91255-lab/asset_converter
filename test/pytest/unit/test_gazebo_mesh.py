import shlex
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


@pytest.mark.parametrize("collision_source", [
    "package", "relative-package-dir", "absolute", "relative", "file",
])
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
        "relative-package-dir": "package://parts/collision/cover.stl",
        "absolute": str(collision),
        "relative": str(collision.relative_to(gazebo_model.parent)),
        "file": collision.as_uri(),
    }[collision_source]
    _add_meshes(gazebo_model, visual="package://parts/visual/cover.stl", collision=collision_uri)
    expected = {"visual": visual.read_bytes(), "collision": collision.read_bytes()}
    # Regression: a package directory relative to the URDF also resolves both STL files.
    package_dir = package
    if collision_source == "relative-package-dir":
        package_dir = package.relative_to(gazebo_model.parent)
    product = convert_model("gazebo", gazebo_model, tmp_path / "out", packages={"parts": package_dir})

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


@pytest.mark.parametrize("relative_package_dir", [False, True], ids=["absolute-package-dir", "relative-package-dir"])
def test_obj_material_and_texture_resolve_after_relocation(
    gazebo_model, tmp_path, textured_obj, relative_package_dir,
):
    package = textured_obj["mesh"].parent
    # Regression: mtllib and map_Kd still resolve from the OBJ and MTL directories.
    package_dir = package.relative_to(gazebo_model.parent) if relative_package_dir else package
    pixels = textured_obj["texture"].read_bytes()
    product = convert_model("gazebo", gazebo_model, tmp_path / "out", packages={"parts": package_dir})
    package.rename(tmp_path / "unavailable")
    model_dir = product.parent.rename(tmp_path / "relocated")

    uri, = ET.parse(model_dir / product.name).findall(".//visual/geometry/mesh/uri")
    meshes = model_dir / "meshes"
    obj = _bundled_path(model_dir, uri.text, meshes)
    mtl = _bundled_path(obj.parent, _reference(obj, "mtllib"), meshes)
    texture = _bundled_path(mtl.parent, _reference(mtl, "map_Kd"), meshes)
    assert texture.read_bytes() == pixels


@pytest.mark.parametrize(("directive", "options"), [
    ("map_Kd", "-s 1 2 3 -o -0.5 0"),
    ("bump", "-bm 0.25"),
    ("disp", ""),
])
def test_mtl_texture_options_and_quoted_filename(
    gazebo_model, tmp_path, textured_obj, directive, options,
):
    package = textured_obj["mesh"].parent
    texture = textured_obj["texture"]
    texture = texture.rename(texture.with_name("red paint.ppm"))
    pixels = texture.read_bytes()
    textured_obj["material"].write_text(
        f'newmtl paint\n{directive} {options} "textures/red paint.ppm"\n'
    )
    product = convert_model("gazebo", gazebo_model, tmp_path / "out", packages={"parts": package})
    package.rename(tmp_path / "unavailable")

    meshes = product.parent / "meshes"
    uri, = ET.parse(product).findall(".//visual/geometry/mesh/uri")
    obj = _bundled_path(product.parent, uri.text, meshes)
    mtl = _bundled_path(obj.parent, _reference(obj, "mtllib"), meshes)
    *bundled_options, reference = shlex.split(_reference(mtl, directive))
    assert bundled_options == options.split()
    assert _bundled_path(mtl.parent, reference, meshes).read_bytes() == pixels


def test_same_name_objs_keep_distinct_materials_and_textures(gazebo_model, tmp_path, textured_obj):
    visual = textured_obj["mesh"].parent
    collision = shutil.copytree(visual, tmp_path / "collision")
    collision_texture = collision / textured_obj["texture"].relative_to(visual)
    collision_texture.write_bytes(b"P6\n1 1\n255\n\x00\x00\xff")
    _add_meshes(gazebo_model, collision="package://collision/cover.obj")
    expected = {
        "visual": textured_obj["texture"].read_bytes(),
        "collision": collision_texture.read_bytes(),
    }
    packages = {"parts": visual, "collision": collision}
    product = convert_model("gazebo", gazebo_model, tmp_path / "out", packages=packages)
    visual.rename(tmp_path / "unavailable-visual")
    collision.rename(tmp_path / "unavailable-collision")

    meshes = product.parent / "meshes"
    root = ET.parse(product)
    objs, mtls = set(), set()
    for role, pixels in expected.items():
        uri, = root.findall(f".//{role}/geometry/mesh/uri")
        obj = _bundled_path(product.parent, uri.text, meshes)
        mtl = _bundled_path(obj.parent, _reference(obj, "mtllib"), meshes)
        assert _bundled_path(mtl.parent, _reference(mtl, "map_Kd"), meshes).read_bytes() == pixels
        objs.add(obj)
        mtls.add(mtl)
    assert len(objs) == len(mtls) == 2


@pytest.mark.parametrize("missing", ["mesh", "material", "texture"])
def test_missing_mesh_or_dependency_raises_convert_error(gazebo_model, tmp_path, textured_obj, missing):
    package = textured_obj["mesh"].parent
    dependency = textured_obj[missing]
    dependency.unlink()
    out = tmp_path / "out"
    with pytest.raises(ConvertError) as exc:
        convert_model("gazebo", gazebo_model, out, packages={"parts": package})
    assert dependency.name in str(exc.value)
    assert not out.exists()


@pytest.fixture(params=[
    ("1.4.1", "http://www.collada.org/2005/11/COLLADASchema"),
    ("1.5.0", "http://www.collada.org/2008/03/COLLADASchema"),
], ids=["collada-1.4", "collada-1.5"])
def textured_dae(gazebo_model, tmp_path, request):
    version, namespace = request.param
    package = tmp_path / "description"
    mesh = package / "geometry" / "cover.dae"
    mesh.parent.mkdir(parents=True)
    textures = package / "textures"
    textures.mkdir()
    root = ET.Element("COLLADA", xmlns=namespace, version=version)
    library = ET.SubElement(root, "library_images")
    pixels = {"red": b"P6\n1 1\n255\n\xff\x00\x00", "blue": b"P6\n1 1\n255\n\x00\x00\xff"}
    for color, contents in pixels.items():
        (textures / f"{color}.ppm").write_bytes(contents)
        image = ET.SubElement(library, "image", id=color)
        reference = ET.SubElement(image, "init_from")
        if version == "1.5.0":
            reference = ET.SubElement(reference, "ref")
        if color == "red":
            reference.text = "../textures/"
            comment = ET.Comment("Texture filename")
            reference.append(comment)
            comment.tail = f"{color}.ppm"
        else:
            reference.text = f"../textures/{color}.ppm"
    # A 1.4 effect's init_from names an image ID inside the DAE.
    if version == "1.4.1":
        effect = ET.SubElement(ET.SubElement(root, "library_effects"), "effect", id="paint")
        profile = ET.SubElement(effect, "profile_COMMON")
        param = ET.SubElement(profile, "newparam", sid="paintSurface")
        surface = ET.SubElement(param, "surface", type="2D")
        ET.SubElement(surface, "init_from").text = "red"
    extra = ET.SubElement(root, "extra")
    technique = ET.SubElement(extra, "technique", profile="blender")
    technique.append(ET.Comment("Exporter material settings"))
    extension_ns = "{urn:example:blender}"
    material = ET.SubElement(technique, extension_ns + "material", {extension_ns + "slot": "1"})
    ET.SubElement(material, extension_ns + "init_from").text = "paint"
    mesh.write_bytes(b"<!--Before COLLADA-->\n" + ET.tostring(root) + b"\n<!--After COLLADA-->")
    _add_meshes(gazebo_model, visual="package://parts/geometry/cover.dae")
    return package, namespace, version, pixels


@pytest.fixture
def relocated_dae(gazebo_model, tmp_path, textured_dae):
    package, _, _, _ = textured_dae
    product = convert_model("gazebo", gazebo_model, tmp_path / "out", packages={"parts": package})
    original = package.rename(tmp_path / "unavailable") / "geometry" / "cover.dae"
    model_dir = product.parent.rename(tmp_path / "relocated")

    uri, = ET.parse(model_dir / product.name).findall(".//visual/geometry/mesh/uri")
    meshes = model_dir / "meshes"
    dae = _bundled_path(model_dir, uri.text, meshes)
    # A verbatim copy would preserve comments and extensions without exercising the rewrite.
    assert dae.read_bytes() != original.read_bytes()
    return dae, meshes


def test_dae_images_resolve_after_relocation(relocated_dae, textured_dae):
    _, namespace, version, pixels = textured_dae
    dae, meshes = relocated_dae
    tree = ET.parse(dae)
    ns = {"": namespace}
    for color, contents in pixels.items():
        path = f"library_images/image[@id='{color}']/init_from"
        if version == "1.5.0":
            path += "/ref"
        reference = tree.findtext(path, namespaces=ns)
        assert _bundled_path(dae.parent, reference, meshes).read_bytes() == contents
    if version == "1.4.1":
        assert tree.findtext(".//surface/init_from", namespaces=ns) == "red"


def test_dae_rewrite_preserves_foreign_extension(relocated_dae, textured_dae):
    """Regression: nested extension elements and attributes retain their namespace."""
    dae, _ = relocated_dae
    _, namespace, _, _ = textured_dae
    ns = {"": namespace, "ext": "urn:example:blender"}
    material = ET.parse(dae).find("extra/technique[@profile='blender']/ext:material", ns)
    assert material is not None
    assert material.get("{urn:example:blender}slot") == "1"
    assert material.findtext("ext:init_from", namespaces=ns) == "paint"


def test_dae_rewrite_preserves_xml_comment(relocated_dae, textured_dae):
    dae, _ = relocated_dae
    _, namespace, _, _ = textured_dae
    parser = ET.XMLParser(target=ET.TreeBuilder(insert_comments=True))
    tree = ET.parse(dae, parser)
    technique = tree.find("extra/technique", {"": namespace})
    assert technique is not None
    assert technique[0].tag is ET.Comment
    assert technique[0].text == "Exporter material settings"
    image = tree.find("library_images/image[@id='red']", {"": namespace})
    assert [comment.text for comment in image.iter(ET.Comment)] == ["Texture filename"]


def test_dae_rewrite_drops_comments_outside_root(relocated_dae):
    dae, _ = relocated_dae
    contents = dae.read_bytes()
    assert b"<!--Exporter material settings-->" in contents
    assert b"Before COLLADA" not in contents
    assert b"After COLLADA" not in contents


def test_malformed_dae_raises_convert_error(gazebo_model, tmp_path):
    """Regression: the bundler reports malformed mesh XML as a conversion error."""
    (tmp_path / "broken.dae").write_text("<COLLADA>")
    _add_meshes(gazebo_model, visual="package://parts/broken.dae")
    out = tmp_path / "out"
    with pytest.raises(ConvertError, match=r"broken\.dae") as exc:
        convert_model("gazebo", gazebo_model, out, packages={"parts": tmp_path})
    assert isinstance(exc.value.__cause__, ET.ParseError)
    assert not out.exists()


def test_http_dae_texture_raises_convert_error(gazebo_model, tmp_path):
    """Regression: an HTTP image URI fails specifically at scheme validation."""
    reference = "http://example.invalid/red.ppm"
    (tmp_path / "cover.dae").write_text(
        '<COLLADA xmlns="http://www.collada.org/2005/11/COLLADASchema" version="1.4.1">'
        f"<library_images><image><init_from>{reference}</init_from></image></library_images></COLLADA>"
    )
    _add_meshes(gazebo_model, visual="package://parts/cover.dae")
    out = tmp_path / "out"
    with pytest.raises(ConvertError, match="unsupported URI scheme 'http'") as exc:
        convert_model("gazebo", gazebo_model, out, packages={"parts": tmp_path})
    assert reference in str(exc.value)
    assert not out.exists()


def test_missing_dae_texture_raises_convert_error_without_output(gazebo_model, tmp_path, textured_dae):
    package, _, _, _ = textured_dae
    (package / "textures" / "blue.ppm").unlink()
    out = tmp_path / "out"
    with pytest.raises(ConvertError) as exc:
        convert_model("gazebo", gazebo_model, out, packages={"parts": package})
    assert "blue.ppm" in str(exc.value)
    assert not out.exists()
