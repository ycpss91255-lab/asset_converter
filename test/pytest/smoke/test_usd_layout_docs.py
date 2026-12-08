from pathlib import Path
import re

import pytest


LAYOUT = {
    "Payload", "Contents.usda", "Geometry.usda", "GeometryLibrary.usdc",
    "Materials.usda", "MaterialsLibrary.usdc", "Physics.usda",
}


@pytest.mark.parametrize("name", ["README.md", "README.ja.md", "README.zh-CN.md", "README.zh-TW.md"])
def test_readme_documents_native_usd_layers(name):
    tests = Path(__file__).resolve().parents[1]
    # devel-test copies test/pytest to /pytest_test and the READMEs to /lint.
    docs_root = Path("/lint") if tests == Path("/pytest_test") else tests.parents[1]
    readme = docs_root / name
    assert readme.is_file(), f"missing documentation input: {readme.resolve()}"
    content = readme.read_text(encoding="utf-8")
    pages = [content]
    for target in re.findall(r"\]\(([^\s)#]+\.md)(?:#[^)]*)?\)", content):
        linked = readme.parent / target
        if Path(target).parts[0] in {"doc", "docs"} and linked.is_file():
            pages.append(linked.read_text(encoding="utf-8"))
    assert any(all(layer in page for layer in LAYOUT) for page in pages), (
        f"{name} must describe the native USD layers or link to their documentation"
    )
