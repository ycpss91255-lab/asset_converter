import json
import os
from pathlib import Path


def test_docker_test_includes_passing_robot_body_report():
    """The required build target must consume the isolated validator's result."""
    assert "SIMREADY_REPORT" in os.environ, "missing report from the validator stage"
    report = json.loads(Path(os.environ["SIMREADY_REPORT"]).read_text())
    (asset, result), = report.items()
    assert Path(asset).name == "gate_arm.usda"
    assert (result["profile_id"], result["profile_version"]) == ("Robot-Body", "2.1.0")
    assert result["simready_validate_version"] == "2026.10.0"
    features = result["features_summary"]
    # The copied report includes packaging results alongside the gated physics rules.
    assert {"FET003_RigidBody.0-2-0", "FET004_Multibody.0-2-0",
            "CAP033_SimReadyPackage.0-3-0"} <= features.keys()
