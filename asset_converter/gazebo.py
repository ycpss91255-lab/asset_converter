"""Gazebo conversion backend."""

import re
import shutil
import subprocess
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path

from asset_converter.convert import ConvertError
from asset_converter.gazebo_mesh import bundle_meshes
from asset_converter.loss_report import LossReport


_ANSI = re.compile(r"\x1b\[[0-?]*[ -/]*[@-~]")
_DIAGNOSTIC = re.compile(r"\b(?:error|warning)\b|is not modeled in sdf", re.IGNORECASE)


def _gz_sdf(option: str, path: Path) -> bytes:
    try:
        result = subprocess.run(["gz", "sdf", option, path], capture_output=True)
    except FileNotFoundError as exc:
        raise ConvertError("Gazebo requires 'gz' on PATH (gz-harmonic or gz-ionic)") from exc
    except OSError as exc:
        raise ConvertError(f"cannot run gz sdf {option}: {exc}") from exc

    # Ionic can exit successfully after reporting a parser failure on stderr.
    stderr = _ANSI.sub("", result.stderr.decode("utf-8", errors="replace"))
    if result.stdout.lstrip().startswith(b"The 'gz' command provides a command line interface"):
        raise ConvertError("gz sdf is unavailable (on Ionic, install sdformat15-cli)")
    diagnostic = next((line.strip() for line in stderr.splitlines() if _DIAGNOSTIC.search(line)), "")
    if diagnostic or result.returncode:
        detail = diagnostic or " ".join(stderr.split()) or f"exit code {result.returncode}"
        raise ConvertError(f"gz sdf {option} failed: {detail}")
    return result.stdout


def _parse_urdf(urdf: Path, stage: Path) -> ET.Element:
    with tempfile.TemporaryDirectory(dir=stage) as tmp:
        source = Path(tmp) / urdf.name
        shutil.copyfile(urdf, source)
        for link in ET.parse(source).getroot().findall("link"):
            if link.find("inertial") is None:
                raise ConvertError(f"URDF link {link.get('name')!r} has no <inertial>")
        stdout = _gz_sdf("-p", source)

    try:
        root = ET.fromstring(stdout)
    except (ET.ParseError, ValueError, LookupError) as exc:
        raise ConvertError(f"gz sdf -p returned invalid XML: {exc}") from exc
    if root.tag != "sdf" or not root.get("version"):
        raise ConvertError("gz sdf -p must return a versioned <sdf> root")
    if len(root) != 1 or root[0].tag != "model" or root[0].find("link") is None:
        raise ConvertError("gz sdf -p must return a single model with at least one link")
    return root


def convert_into(urdf, stage, packages, contact, drives, sensor_list, report: LossReport) -> Path:
    root = _parse_urdf(urdf, stage)
    name = root.find("model").get("name", "")
    if not name or Path(name).name != name or name == "..":
        raise ConvertError(f"invalid Gazebo model directory name: {name!r}")
    directory = stage / name
    directory.mkdir()
    bundle_meshes(root, urdf.parent, packages or {}, directory / "meshes")
    product = directory / "model.sdf"
    ET.ElementTree(root).write(product, encoding="utf-8", xml_declaration=True)
    if b"Valid." not in _gz_sdf("-k", product).splitlines():
        raise ConvertError("gz sdf -k did not confirm that model.sdf is valid")

    config = ET.Element("model")
    ET.SubElement(config, "name").text = name
    ET.SubElement(config, "version").text = "1.0"
    ET.SubElement(config, "sdf", version=root.attrib["version"]).text = product.name
    ET.indent(config)
    ET.ElementTree(config).write(directory / "model.config", encoding="utf-8", xml_declaration=True)
    return product.relative_to(stage)
