"""Bundle the files referenced by SDF mesh URIs in a staged Gazebo model."""

import hashlib
import os
import re
import shutil
import xml.etree.ElementTree as ET
from collections.abc import Callable, Mapping
from pathlib import Path

from asset_converter.convert import ConvertError
from asset_converter.preflight import obj_material_libraries, resolve_mesh_uri


# MTL map options precede the filename. Offset, scale and turbulence accept
# one to three numbers, -mm takes two values, and the other options take one.
_NUMBER = r"[+-]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][+-]?\d+)?"
_MAP_OPTIONS = re.compile(
    rf"(?:(?:-[ost](?:\s+{_NUMBER}){{1,3}}|-mm\s+\S+\s+\S+|-\w+\s+\S+)\s+)*"
)
_TEXTURE_DIRECTIVES = {"bump", "disp", "decal", "refl", "norm"}


def _copy_asset(
    source: Path, meshes: Path, rewrite: Callable[[str, Path, Path], str] | None = None,
) -> str:
    # Hash the source path because identical OBJ text in different directories
    # can reference different material libraries with the same filename.
    digest = hashlib.sha256(os.fsencode(source.parent.resolve() / source.name)).hexdigest()
    destination = meshes / (digest + source.suffix.lower())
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


def bundle_meshes(
    root: ET.Element, urdf_dir: Path, packages: Mapping[str, str | Path], meshes: Path,
) -> None:
    meshes.mkdir()
    for uri in root.iterfind(".//mesh/uri"):
        reference = (uri.text or "").strip()
        # sdformat translates URDF package:// to model:// while parsing.
        if reference.startswith("model://"):
            reference = "package://" + reference.removeprefix("model://")
        source, problem = resolve_mesh_uri(reference, urdf_dir, packages)
        if problem:
            raise ConvertError(problem)
        rewrite = _bundle_libraries if source.suffix.lower() == ".obj" else None
        try:
            name = _copy_asset(source, meshes, rewrite)
        except OSError as exc:
            raise ConvertError(f"cannot bundle mesh {reference!r}: {exc}") from exc
        uri.text = (Path(meshes.name) / name).as_posix()
