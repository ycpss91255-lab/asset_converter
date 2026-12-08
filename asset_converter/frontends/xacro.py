"""Prepare a URDF for the backends using the entry model's directory for assets."""

from __future__ import annotations

import json
import sys
from pathlib import Path

from asset_converter.preflight import resolve_mesh_uri


def _expand(source: Path, destination: Path, roots: dict[str, str], args: dict[str, str]) -> None:
    import xacro
    from xacro import substitution_args

    def find_package(name: str) -> str:
        if name not in roots:
            raise ValueError(f"package '{name}' not in package map")
        return roots[name]

    relative_to_include = xacro.abs_filename_spec

    def include_filename(filename: str) -> str:
        if filename.startswith("package://"):
            path, problem = resolve_mesh_uri(filename, source.parent, roots)
            if problem:
                raise ValueError(problem)
            return str(path)
        return relative_to_include(filename)

    # Keep xacro's evaluation order (including conditionals and nested includes).
    # Only package lookup and the interpretation of package:// filenames change.
    substitution_args._eval_find = find_package
    xacro.abs_filename_spec = include_filename
    document = xacro.process_file(str(source), mappings=args)
    for tag in ("mesh", "texture"):
        for element in document.getElementsByTagName(tag):
            filename = element.getAttribute("filename")
            if filename and "://" not in filename and not Path(filename).is_absolute():
                element.setAttribute("filename", str(source.parent / filename))
    destination.write_bytes(document.documentElement.toxml(encoding="utf-8"))


if __name__ == "__main__":
    try:
        _expand(Path(sys.argv[1]), Path(sys.argv[2]), *json.load(sys.stdin))
    except Exception as exc:
        sys.exit(str(exc))
