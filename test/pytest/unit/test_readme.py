"""Check user-facing Isaac documentation in each supported language."""

import re
import shlex
import tomllib
from pathlib import Path

import pytest

from asset_converter import validation


_SUITE = Path(__file__).resolve().parents[1]
_READMES = ["README.md", "README.ja.md", "README.zh-CN.md", "README.zh-TW.md"]


def _read_readme(filename):
    path = _SUITE / filename
    if not path.is_file():
        path = _SUITE.parents[1] / filename
    return path.read_text(encoding="utf-8")


@pytest.mark.parametrize("filename", _READMES)
def test_readme_documents_validate_for_sim_asset_ci(filename):
    readme = _read_readme(filename)
    sections = re.split(r"^##[ \t]+", readme, flags=re.MULTILINE)
    assert any(
        "sim_asset" in section and re.search(r"\bCI\b", section, re.I | re.ASCII)
        and re.search(r"python(?:3)?\s+-m\s+asset_converter\s+validate\s+\S+", section)
        for section in sections
    ), f"{filename} needs a validate invocation for sim_asset CI"


@pytest.mark.parametrize("filename", _READMES)
def test_readme_documents_validate_sensor_root(filename):
    sections = re.split(r"^##[ \t]+", _read_readme(filename), flags=re.MULTILINE)
    section = next((part for part in sections if "sim_asset CI" in part.partition("\n")[0]), None)
    assert section is not None, f"{filename} is missing the sim_asset CI section"
    fence = r"^```[^\n]*\n(.*?)^```"
    assert "--sensor-root" in re.sub(fence, "", section, flags=re.M | re.S), (
        f"{filename} must explain --sensor-root in the validate section"
    )
    command = re.compile(
        r"^python3? -m asset_converter validate\b[^\n#]*[ \t]--sensor-root[= \t]+\S+", re.M
    )
    examples = re.findall(fence, section, flags=re.M | re.S)
    assert any(command.search(example.replace("\\\n", " ")) for example in examples), (
        f"{filename} needs a validate example with --sensor-root"
    )


@pytest.mark.parametrize("filename", _READMES)
def test_readme_documents_unit_check_limits_and_override(filename):
    content = _read_readme(filename)
    sections = re.split(r"^#{1,6}[ \t]+", content, flags=re.MULTILINE)
    section = next((part for part in sections if "--skip-unit-check" in part), None)
    assert section is not None, f"{filename} is missing --skip-unit-check"

    def values(unit):
        number = r"(?<![\d.])(\d+(?:[,_ ]\d{3})*(?:\.\d+)?)"
        matches = re.findall(rf"{number}\s*(?:{unit})", section, re.I)
        return {float(re.sub(r"[,_ ]", "", match)) for match in matches}

    metres = values(r"m(?![a-z])|公尺|米|メートル")
    millimetres = values(r"mm(?![a-z])|公釐|毫米|ミリメートル")
    extents = metres | {mm / 1000 for mm in millimetres}
    assert extents == {validation.MIN_MESH_EXTENT_M, validation.MAX_MESH_EXTENT_M}
    kilograms = r"(?:kg|公斤|千克|キログラム)"
    assert validation.MAX_LINK_MASS_KG in values(rf"{kilograms}(?!\s*/)")
    assert validation.MAX_COLLISION_DENSITY_KG_M3 in values(rf"{kilograms}/m³")

    assert "--skip-unit-check" in content
    for limit in (
        r"(?<![\d.])50\s*(?:m(?!m)|公尺|米|メートル)",
        r"(?<![\d.])(?:1\s*(?:mm|毫米|公釐|ミリメートル)|0\.001\s*(?:m|公尺|米|メートル))",
        r"(?<![\d.])10[,_ ]?000\s*(?:kg|公斤|千克|キログラム)",
    ):
        assert re.search(limit, content, re.I), f"{filename} is missing unit-check limit {limit}"


@pytest.mark.parametrize("filename", _READMES)
def test_isaac_ground_contact_limitation(filename):
    readme = _read_readme(filename)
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
    readme = _read_readme(filename)
    sections = re.split(r"(?=^#{1,6}[ \t]+)", readme, flags=re.MULTILINE)
    turn = r"(?:2\s*(?:π|pi)|360\s*°)"
    angle_range = re.compile(rf"(?:±|\+/-)\s*{turn}|[-−]\s*{turn}\s*[,，]\s*\+?\s*{turn}", re.I)
    assert any(
        "continuous" in section.lower() and "PhysX" in section and angle_range.search(section)
        for section in sections
    ), f"{filename} must document the PhysX ±2π range for continuous joints"


@pytest.mark.parametrize("filename", _READMES)
def test_readme_documents_color_variants(filename):
    readme = _read_readme(filename)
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
    readme = _read_readme(filename)
    assert "scene.toml" in readme
    assert re.search(r"\bschema\s*=\s*1\b", readme)
    for field in ("robot", "objects", "model", "name", "pose", "xyz", "rpy", "environment",
                  "ground", "physics", "gravity", "step_s", "light", "type", "color_rgb",
                  "cast_shadows", "spot", "outer_angle_rad"):
        assert re.search(rf"\b{field}\b", readme, flags=re.ASCII), f"{filename} omits {field}"


@pytest.mark.parametrize("filename", _READMES)
def test_readme_documents_user_robot_workflow(filename):
    readme = _read_readme(filename)
    sections = re.split(r"^##[ \t]+", readme, flags=re.MULTILINE)
    workflows = [section for section in sections if "solidworks" in section.lower()]
    assert workflows, f"{filename} needs a SolidWorks-to-USD workflow for the user's own robot"

    # Each translation must show the same CLI arguments exercised by the e2e test.
    fixture = (_SUITE / "fixtures/tilt_tray/README.md").read_text(encoding="utf-8")
    example = fixture.split("```bash\n", 1)[1].split("\n```", 1)[0]
    expected = shlex.split(example.replace("\\\n", " "))
    for section in workflows:
        export = re.search(r"export|匯出|導出|导出|エクスポート|書き出|出力", section, re.I)
        prepare = "urdf" in section.lower() and "package://" in section
        commands = re.findall(r"^```bash\n(.*?)\n```", section, re.MULTILINE | re.DOTALL)
        arguments = [shlex.split(cmd.replace("\\\n", " ")) for cmd in commands]
        if export and prepare and expected in arguments:
            return
    pytest.fail(f"{filename} must cover URDF export, package:// meshes and the tested USD command")
