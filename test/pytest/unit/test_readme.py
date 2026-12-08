"""The Isaac ground-contact limitation is documented in every README (#166)."""

import re
from pathlib import Path

import pytest


@pytest.mark.parametrize(
    "filename", ["README.md", "README.ja.md", "README.zh-CN.md", "README.zh-TW.md"]
)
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
