from pathlib import Path


def test_unit_module_with_duplicate_basename():
    assert Path(__file__).parent.name == "unit"
