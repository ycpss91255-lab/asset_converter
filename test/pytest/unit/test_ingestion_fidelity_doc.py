"""Check the ADR-0020 assessment and the evidence readers can follow."""

import re
from pathlib import Path

import pytest


SUITE = Path(__file__).resolve().parents[1]
# devel-test places the READMEs alongside the copied pytest suite.
ROOT = SUITE if SUITE == Path("/pytest_test") else SUITE.parents[1]
DOC = Path("doc/ingestion-fidelity.md")


def test_ingestion_fidelity_assessment():
    path = ROOT / DOC
    assert path.is_file(), f"Missing {path}"
    content = path.read_text(encoding="utf-8")
    lines = content.splitlines()
    header = next((i for i, line in enumerate(lines) if "|" in line and "判定" in line), None)
    assert header is not None, "Missing the assessment table"
    separator = lines[header + 1].strip().strip("|").split("|")
    assert len(separator) == 4
    assert all(re.fullmatch(r":?-+:?", cell.strip()) for cell in separator)

    follow_ups = []
    for line in lines[header + 2:]:
        if "|" not in line:
            break
        cells = [cell.strip() for cell in line.strip().removeprefix("|").removesuffix("|").split("|")]
        assert len(cells) == 4, line
        item, verdict, evidence, follow_up = cells
        assert item and re.search(r"^(?:原則)?(?:仍?適用|已被?取代|部分完成)", verdict.strip("*`")), line
        assert re.search(r"[\w./-]+(?::\d+|#L\d+)|\btest_\w+\b(?!\.py)", evidence, re.ASCII), item
        follow_ups.append(follow_up)
    assert len(follow_ups) >= 8, "Expected the seven ADR items and the importer update"
    issues = set(re.findall(r"#\d+\b", " ".join(follow_ups), re.ASCII))
    assert {"#244", "#245", "#74", "#38", "#242"} <= issues

    tests = SUITE if ROOT == SUITE else ROOT / "test"
    files = list(tests.rglob("test_*.py"))
    definition = re.compile(r"^[ \t]*(?:async )?def (test_\w+)\s*\(", re.M)
    definitions = {name for file in files for name in definition.findall(file.read_text(encoding="utf-8"))}
    references = set(re.findall(r"\btest_\w+(?:\.py)?", content, re.ASCII))
    unknown = references - definitions - {file.name for file in files}
    assert not unknown, f"Unknown test references: {sorted(unknown)}"


@pytest.mark.parametrize("name", ["README.md", "README.ja.md", "README.zh-CN.md", "README.zh-TW.md"])
def test_readme_links_ingestion_fidelity(name):
    readme = (ROOT / name).read_text(encoding="utf-8")
    assert re.search(r"\[[^\]\n]+\]\((?:\./)?doc/ingestion-fidelity\.md\)", readme), name
