"""Bundle the files referenced by SDF mesh URIs in a staged Gazebo model."""

import hashlib
import os
import re
import shutil
import xml.etree.ElementTree as ET
from collections.abc import Callable, Mapping
from pathlib import Path
from urllib.parse import quote, unquote, urlsplit, urlunsplit

from asset_converter.convert import ConvertError
from asset_converter.preflight import obj_material_libraries, resolve_mesh_uri


# MTL map options precede the filename. Offset, scale and turbulence accept
# one to three numbers, -mm takes two values, and the other options take one.
_NUMBER = r"[+-]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][+-]?\d+)?"
_MAP_OPTIONS = re.compile(
    rf"(?:(?:-[ost](?:\s+{_NUMBER}){{1,3}}|-mm\s+\S+\s+\S+|-\w+\s+\S+)\s+)*"
)
_TEXTURE_DIRECTIVES = {"bump", "disp", "decal", "refl", "norm"}


def _asset_destination(source: Path, meshes: Path) -> Path:
    # Hash the source path because identical OBJ text in different directories
    # can reference different material libraries with the same filename.
    digest = hashlib.sha256(os.fsencode(source.parent.resolve() / source.name)).hexdigest()
    return meshes / (digest + source.suffix.lower())


def _copy_asset(
    source: Path, meshes: Path, rewrite: Callable[[str, Path, Path], str] | None = None,
) -> str:
    destination = _asset_destination(source, meshes)
    if destination.exists():
        return destination.name

    if rewrite is None:
        shutil.copyfile(source, destination)
    else:
        with source.open(errors="surrogateescape", newline="") as src, destination.open(
            "w", errors="surrogateescape", newline=""
        ) as dst:
            for line in src:
                dst.write(rewrite(line, source.parent, meshes))
    return destination.name


def _bundle_libraries(line: str, base: Path, meshes: Path) -> str:
    libraries = obj_material_libraries(line)
    if not libraries:
        return line
    names = [_copy_asset(base / lib, meshes, _bundle_texture) for lib in libraries]
    return "mtllib " + " ".join(names) + "\n"


def _bundle_texture(line: str, base: Path, meshes: Path) -> str:
    fields = line.partition("#")[0].split(maxsplit=1)
    if len(fields) != 2:
        return line
    directive, args = fields
    key = directive.lower()
    # map_aat switches texture anti-aliasing on or off.
    if key == "map_aat" or (not key.startswith("map_") and key not in _TEXTURE_DIRECTIVES):
        return line
    args = args.strip()
    options = _MAP_OPTIONS.match(args).group()
    filename = args[len(options):]
    if filename.startswith('"') and filename.endswith('"'):
        filename = filename[1:-1]
    name = _copy_asset(base / filename, meshes)
    return f"{directive} {options}{name}\n"


def _use_default_namespaces(element: ET.Element, inherited: str = "") -> None:
    # Gazebo's COLLADA reader looks up unprefixed element names. Keep namespace
    # changes on extension elements local to their subtrees.
    qualified, _, local_name = element.tag.rpartition("}")
    element.tag = local_name
    namespace = qualified.removeprefix("{")
    if namespace != inherited:
        element.set("xmlns", namespace)
    for child in element:
        if isinstance(child.tag, str):
            _use_default_namespaces(child, namespace)


def _bundle_dae(source: Path, meshes: Path, packages: Mapping[str, Path]) -> str:
    destination = _asset_destination(source, meshes)
    if destination.exists():
        return destination.name

    # TreeBuilder retains comments inside the document element.
    parser = ET.XMLParser(target=ET.TreeBuilder(insert_comments=True))
    tree = ET.parse(source, parser=parser)
    root = tree.getroot()
    namespace = root.tag.rpartition("}")[0].removeprefix("{")
    ns = {"": namespace}
    changed = False
    for init in root.iterfind("library_images/image/init_from", ns):
        # 1.4 stores the URI as text. In 1.5 only <ref> names an external file.
        node = init.find("ref", ns) if any(isinstance(child.tag, str) for child in init) else init
        if node is None:
            continue
        # A comment can split the URI between the element text and comment tails.
        comments = [child for child in node if child.tag is ET.Comment]
        reference = ((node.text or "") + "".join(child.tail or "" for child in comments)).strip()
        if not reference or reference.startswith(("#", "data:")):
            continue
        uri = urlsplit(reference)
        if not uri.scheme or (uri.scheme == "file" and uri.netloc in ("", "localhost")):
            texture = source.parent / unquote(uri.path)
        else:
            texture, problem = resolve_mesh_uri(reference, source.parent, packages)
            if problem:
                raise ConvertError(f"cannot bundle texture in {source}: {problem}")
        name = _copy_asset(texture, meshes)
        node.text = urlunsplit(("", "", quote(name), uri.query, uri.fragment))
        for comment in comments:
            comment.tail = None
        changed = True

    if changed:
        _use_default_namespaces(root)
        tree.write(destination, encoding="utf-8", xml_declaration=True)
    else:
        shutil.copyfile(source, destination)
    return destination.name


def bundle_meshes(
    root: ET.Element, urdf_dir: Path, packages: Mapping[str, str | Path], meshes: Path,
) -> None:
    meshes.mkdir()
    package_dirs = {name: (urdf_dir / path).absolute() for name, path in packages.items()}
    for uri in root.iterfind(".//mesh/uri"):
        reference = (uri.text or "").strip()
        # sdformat translates URDF package:// to model:// while parsing.
        if reference.startswith("model://"):
            reference = "package://" + reference.removeprefix("model://")
        source, problem = resolve_mesh_uri(reference, urdf_dir, package_dirs)
        if problem:
            raise ConvertError(problem)
        try:
            if source.suffix.lower() == ".dae":
                name = _bundle_dae(source, meshes, package_dirs)
            else:
                rewrite = _bundle_libraries if source.suffix.lower() == ".obj" else None
                name = _copy_asset(source, meshes, rewrite)
        except (OSError, ET.ParseError) as exc:
            raise ConvertError(f"cannot bundle mesh {reference!r}: {exc}") from exc
        uri.text = (Path(meshes.name) / name).as_posix()
