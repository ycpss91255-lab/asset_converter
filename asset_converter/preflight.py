"""Pre-flight validation of a URDF before model conversion.

Collects *all* problems before conversion instead of failing on the first:

* mesh file missing
* unsupported mesh extension for the target (case-insensitive)
* unsupported URI scheme (supported: ``package://``, ``file://``, relative
  and absolute paths)
* ``package://`` name not present in the package map
* OBJ whose ``mtllib`` file is missing
* implausible scaled mesh dimensions, link mass or mass-to-size ratio
* Isaac link with collision geometry but no positive inertial mass
* unexpanded xacro expressions (``${...}`` / ``$(...)``) in any attribute
  of the URDF passed to preflight

No simulator backend or pxr required.
"""

from __future__ import annotations

import math
import re
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Literal, Mapping
from urllib.parse import unquote, urlparse

from asset_converter.validation import unit_problems

SUPPORTED_MESH_EXTENSIONS = (".stl", ".obj", ".dae")
_MESH_EXTENSIONS_BY_TARGET = {
    "isaac": SUPPORTED_MESH_EXTENSIONS,
    "gazebo": SUPPORTED_MESH_EXTENSIONS,
    "mujoco": (".stl", ".obj", ".msh"),
}
_XACRO_EXPR = re.compile(r"\$\{[^}]*\}|\$\([^)]*\)")


class PreflightError(ValueError):
    """The URDF failed pre-flight checks; ``problems`` lists every issue."""

    def __init__(self, problems: list[str]):
        self.problems = list(problems)
        super().__init__(
            f"{len(self.problems)} pre-flight problem(s):\n"
            + "\n".join(f"  - {p}" for p in self.problems)
        )


def resolve_mesh_uri(
    uri: str, base: Path, packages: Mapping[str, str | Path]
) -> tuple[Path | None, str | None]:
    """Return (path, None) or (None, problem)."""
    if "://" not in uri:
        p = Path(uri)
        return (p if p.is_absolute() else base / p), None
    parsed = urlparse(uri)
    scheme = parsed.scheme.lower()
    if scheme == "file":
        return Path(unquote(parsed.netloc + parsed.path)), None
    if scheme == "package":
        name = parsed.netloc
        if name not in packages:
            return None, f"package '{name}' not in package map: {uri}"
        root = Path(packages[name])
        if not root.is_absolute():
            root = base / root  # relative to the URDF dir, like convert.py
        return root / unquote(parsed.path).lstrip("/"), None
    return None, f"unsupported URI scheme '{scheme}': {uri}"


def obj_material_libraries(line: str) -> list[str]:
    """Return the library names from an OBJ mtllib statement."""
    if line.lstrip().startswith("mtllib"):
        keyword, *names = line.partition("#")[0].split()
        if keyword == "mtllib":
            return names
    return []


def _has_positive_mass(link: ET.Element) -> bool:
    mass = link.find("inertial/mass")
    if mass is None:
        return False
    try:
        value = float(mass.get("value", ""))
    except ValueError:
        return False
    return math.isfinite(value) and value > 0


def check_urdf(
    urdf_path: str | Path,
    packages: Mapping[str, str | Path] | None = None,
    *,
    target: Literal["isaac", "gazebo", "mujoco"] = "isaac",
    skip_unit_check: bool = False,
) -> ET.Element:
    """Return the URDF root or raise PreflightError listing the target's problems."""
    urdf_path = Path(urdf_path)
    try:
        root = ET.parse(str(urdf_path)).getroot()
    except (ET.ParseError, OSError) as e:
        raise PreflightError([f"cannot parse URDF {urdf_path}: {e}"]) from e

    packages = packages or {}
    supported_extensions = _MESH_EXTENSIONS_BY_TARGET[target]
    problems: list[str] = []
    for el in root.iter():
        for attr, value in el.attrib.items():
            if _XACRO_EXPR.search(value):
                problems.append(
                    f"unexpanded xacro expression in <{el.tag}> "
                    f"{attr}=\"{value}\" (expand xacro before converting)"
                )
    mesh_paths = {}
    for mesh in root.iter("mesh"):
        uri = mesh.get("filename")
        if not uri:
            problems.append("mesh element without filename")
            continue
        path, problem = resolve_mesh_uri(uri, urdf_path.parent, packages)
        if problem:
            problems.append(problem)
            continue
        ext = path.suffix.lower()
        if ext not in supported_extensions:
            problems.append(f"unsupported mesh extension '{ext.lstrip('.')}': {uri}")
        if not path.is_file():
            problems.append(f"mesh file not found: {uri} ({path})")
            continue
        if ext in supported_extensions:
            mesh_paths[mesh] = path
        if ext == ".obj":
            with path.open(errors="surrogateescape") as obj:
                for line in obj:
                    for mtl in obj_material_libraries(line):
                        if not (path.parent / mtl).is_file():
                            problems.append(f"mtllib '{mtl}' missing for OBJ: {uri}")
    if not skip_unit_check:
        problems.extend(unit_problems(root, mesh_paths))
    if target == "isaac":
        for link in root.findall("link[collision]"):
            if not _has_positive_mass(link):
                problems.append(
                    f"link {link.get('name')!r} has collision and requires a positive inertial mass"
                )
    if problems:
        raise PreflightError(problems)
    return root
