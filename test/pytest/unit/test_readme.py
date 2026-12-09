"""Check user-facing Isaac documentation in each supported language."""

import re
import tomllib
from pathlib import Path

import pytest


_READMES = ["README.md", "README.ja.md", "README.zh-CN.md", "README.zh-TW.md"]


@pytest.mark.parametrize("filename", _READMES)
def test_isaac_ground_contact_limitation(filename):
    readme = (Path(__file__).resolve().parents[1] / filename).read_text(encoding="utf-8")
    heading = re.search(r"^(#{1,6})[ \t]+.*Isaac.*$", readme, re.MULTILINE | re.IGNORECASE)
    assert heading, f"{filename} is missing the Isaac section for the ground-contact limitation"

    # Include subsections up to the next heading of equal or higher rank.
    level = len(heading[1])
    section = re.split(
        rf"^#{{1,{level}}}[ \t]+", readme[heading.end():], maxsplit=1, flags=re.MULTILINE
    )[0]
    assert "/physics/collisionApproximateCylinders=true" in section
    assert "UsdGeom.Plane" in section

    words = re.findall(r"[A-Za-z]+|[0-9]+(?:\.[0-9]+)?", section)
    for term in ("PhysX", "6.2", "Cylinder", "Cube", "Mesh", "0.025", "0.1", "40", "0.25"):
        assert term in words, f"{filename} is missing {term} in the Isaac section"


@pytest.mark.parametrize("filename", _READMES)
def test_readme_documents_physx_continuous_joint_wrapping(filename):
    readme = (Path(__file__).resolve().parents[1] / filename).read_text(encoding="utf-8")
    sections = re.split(r"(?=^#{1,6}[ \t]+)", readme, flags=re.MULTILINE)
    turn = r"(?:2\s*(?:π|pi)|360\s*°)"
    angle_range = re.compile(rf"(?:±|\+/-)\s*{turn}|[-−]\s*{turn}\s*[,，]\s*\+?\s*{turn}", re.I)
    assert any(
        "continuous" in section.lower() and "PhysX" in section and angle_range.search(section)
        for section in sections
    ), f"{filename} must document the PhysX ±2π range for continuous joints"


@pytest.mark.parametrize("filename", _READMES)
def test_readme_documents_color_variants(filename):
    readme = (Path(__file__).resolve().parents[1] / filename).read_text(encoding="utf-8")
    assert "--variants" in readme
    assert "--target isaac" in readme
    assert "sim_asset" in readme

    examples = re.findall(r"^```toml[ \t]*\n(.*?)^```", readme, re.MULTILINE | re.DOTALL)
    config = next((tomllib.loads(example) for example in examples if "variant_set" in example), None)
    assert config is not None, f"{filename} is missing the variants TOML example"
    assert config["schema_version"] == "1.0"
    color, = config["variant_set"]
    assert color["name"] == "color"
    assert color["default"] == "wood"
    wood = next(variant for variant in color["variant"] if variant["name"] == "wood")
    assert wood["bindings"]
    for binding in wood["bindings"]:
        assert binding["link"] and binding["material"]


@pytest.mark.parametrize("filename", _READMES)
def test_readme_documents_scene_schema(filename):
    readme = (Path(__file__).resolve().parents[1] / filename).read_text(encoding="utf-8")
    assert "scene.toml" in readme
    assert re.search(r"\bschema\s*=\s*1\b", readme)
    for field in ("robot", "objects", "model", "name", "pose", "xyz", "rpy", "environment",
                  "ground", "physics", "gravity", "step_s", "light", "type", "color_rgb",
                  "cast_shadows", "spot", "outer_angle_rad"):
        assert re.search(rf"\b{field}\b", readme, flags=re.ASCII), f"{filename} omits {field}"
