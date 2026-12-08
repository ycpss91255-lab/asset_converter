"""Run in the validator stage against the converter stage's gate_arm output."""

from importlib import metadata
import json
import os
from pathlib import Path
import subprocess

import pytest
from pxr import Usd, UsdGeom, UsdPhysics


BAD_ROBOT = Path(__file__).resolve().parents[1] / "fixtures/simready/massless.usda"
BLOCKING_RULES = {"com.nvidia.usd.JT.ART.002", "com.nvidia.simready.RB.007"}


def _bypass_guard(*args):
    pass


# Run each negative test once with its guard removed. Only pytest.raises'
# missing-exception failure is expected. A negative test that passes this
# control is an unexpected pass and fails the build.
BYPASSED_GUARD = pytest.param(
    _bypass_guard, id="guard-removed",
    marks=pytest.mark.xfail(
        strict=True, raises=pytest.fail.Exception,
        reason="the negative test must fail when its guard is removed",
    ),
)


@pytest.fixture
def converted_robot():
    path = Path(os.environ["SIMREADY_ROBOT_USD"]).resolve()
    stage = Usd.Stage.Open(str(path))
    assert stage.GetDefaultPrim().GetName() == "gate_arm"
    assert path.parent / "Payload/Contents.usda" in {
        Path(layer.realPath) for layer in stage.GetUsedLayers()
    }
    return stage


def _assert_guide_colliders(stage):
    colliders = [
        prim for prim in Usd.PrimRange.Stage(stage, Usd.TraverseInstanceProxies())
        if prim.HasAPI(UsdPhysics.CollisionAPI)
    ]
    assert colliders, "robot fixture contains no colliders"
    wrong_purpose = [
        str(prim.GetPath()) for prim in colliders
        if UsdGeom.Imageable(prim).ComputePurpose() != UsdGeom.Tokens.guide
    ]
    assert not wrong_purpose, f"colliders without guide purpose: {wrong_purpose}"


def test_converted_colliders_have_guide_purpose(converted_robot):
    _assert_guide_colliders(converted_robot)


@pytest.mark.parametrize("check", [_assert_guide_colliders, BYPASSED_GUARD])
def test_r3_rejects_default_purpose_on_an_instanced_cube(check):
    stage = Usd.Stage.CreateInMemory()
    instance = stage.DefinePrim("/Arm", "Xform")
    instance.GetReferences().AddReference(str(BAD_ROBOT))
    instance.SetInstanceable(True)
    with pytest.raises(AssertionError, match="/Arm/massless_link/collider"):
        check(stage)

    # The same collider inherits guide from its instance root.
    UsdGeom.Imageable(instance).CreatePurposeAttr(UsdGeom.Tokens.guide)
    check(stage)


def _validate(asset, report):
    run = subprocess.run(
        ["simready-validate", "--profile", "Robot-Body", "--version", "2.1.0",
         "-v", "--output", str(report), str(asset)],
        check=False,
    )
    # Exit 1 includes findings outside the scope of this gate.
    assert run.returncode in (0, 1), run.returncode
    return json.loads(report.read_text())[str(asset)]


def _assert_robot_body_rules(result):
    features = result["features_summary"]
    assert {"FET003_RigidBody.0-2-0", "FET004_Multibody.0-2-0"} <= features.keys()
    violations = []
    for name, feature in features.items():
        if not feature["passed"]:
            messages = json.loads(feature["requirement_messages"])
            for rule in BLOCKING_RULES.intersection(messages):
                violations.append((name, rule, messages[rule]))
    assert not violations, violations


def test_validator_environment_has_one_usd_provider():
    assert metadata.version("usd-core") == "26.11"
    with pytest.raises(metadata.PackageNotFoundError):
        metadata.version("usd-exchange")
    for name in ("simready-validate", "simready-foundation-tier-core",
                 "simready-foundation-tier-isaac"):
        assert metadata.version(name) == "2026.10.0", name


def test_robot_body_accepts_converted_robot(converted_robot):
    # The build hands this official report to the ordinary Docker smoke suite.
    result = _validate(converted_robot.GetRootLayer().realPath, Path(os.environ["SIMREADY_REPORT"]))
    _assert_robot_body_rules(result)


@pytest.mark.parametrize("check", [_assert_robot_body_rules, BYPASSED_GUARD])
def test_robot_body_rejects_massless_collision_link(tmp_path, check):
    result = _validate(BAD_ROBOT, tmp_path / "massless.json")
    with pytest.raises(AssertionError, match=r"com\.nvidia\.simready\.RB\.007") as failure:
        check(result)
    assert "/Robot/massless_link" in str(failure.value)
