import importlib
import json
import math
import os
import shutil
import sys
from pathlib import Path

import mujoco
import numpy as np
import pytest
from pxr import Gf, Usd, UsdGeom

from asset_converter.cli import main


_FIXTURES = Path(__file__).resolve().parents[1] / "fixtures"
_CRATE = """<robot name="crate">
  <link name="base">
    <inertial><mass value="1"/>
      <inertia ixx="0.01" iyy="0.01" izz="0.01" ixy="0" ixz="0" iyz="0"/>
    </inertial>
    <visual name="shell"><geometry><mesh filename="crate.obj"/></geometry></visual>
  </link>
</robot>"""


@pytest.fixture
def layout(tmp_path):
    root = tmp_path / "sim_asset"
    (root / "robots").mkdir(parents=True)
    (root / "props").mkdir()
    shutil.copyfile(_FIXTURES / "gazebo/arm.urdf", root / "robots/arm.urdf")
    (root / "props/crate.urdf").write_text(_CRATE)
    shutil.copyfile(_FIXTURES / "simready/base_visual.obj", root / "props/crate.obj")
    scene = tmp_path / "layout.toml"
    shutil.copyfile(_FIXTURES / "scene/layout.toml", scene)
    return scene


def _convert(scene, capsys):
    out = scene.parent / "out"
    rc = main(["scene", str(scene), "--target", "mujoco", "-o", str(out),
               "--package", "sim_asset=sim_asset"])
    return rc, capsys.readouterr()


def _emit(scene, capsys):
    rc, captured = _convert(scene, capsys)
    assert rc == 0, captured.err
    return Path(captured.out.strip()), captured.err


def test_mujoco_scene_output_matches_golden(layout, capsys, assert_golden_tree):
    product, _ = _emit(layout, capsys)
    assert product == layout.parent / "out" / "scene.xml"
    assert_golden_tree("scene-mujoco", product.parent)


def _reference_quat(rpy):
    module = {"harmonic": "gz.math7", "ionic": "gz.math8"}[os.environ["GZ_DISTRO"]]
    gz_math = importlib.import_module(module)
    q = gz_math.Quaterniond(*rpy)
    print(f"Scene rotation reference: {gz_math.__name__}", flush=True)
    return np.array([q.w(), q.x(), q.y(), q.z()])


def test_reference_quat_requires_gz_math(monkeypatch):
    for module in ("gz.math7", "gz.math8"):
        monkeypatch.setitem(sys.modules, module, None)
    with pytest.raises(ModuleNotFoundError, match=r"gz\.math[78]"):
        _reference_quat((0.3, 0.2, 0.1))


def test_scene_attaches_models_and_steps_at_initial_poses(layout, capsys, output_bytes):
    xml, _ = _emit(layout, capsys)
    first = xml.parent.rename(layout.parent / "first")
    xml, _ = _emit(layout, capsys)
    assert output_bytes(xml.parent) == output_bytes(first)
    # The published MJCF must still resolve both instances' mesh assets.
    (layout.parent / "sim_asset").rename(layout.parent / "unmounted")
    model = mujoco.MjSpec.from_file(str(xml)).compile()
    assert model.opt.gravity == pytest.approx((0.25, -0.5, -3.7))
    assert model.opt.timestep == pytest.approx(0.004)
    assert np.count_nonzero(model.geom_type == mujoco.mjtGeom.mjGEOM_PLANE) == 1
    assert model.joint("robot/elbow").type[0] == mujoco.mjtJoint.mjJNT_HINGE

    data = mujoco.MjData(model)
    mujoco.mj_step(model, data)
    # mj_step evaluates world poses at the start of the first Euler step.
    for name, xyz in (("robot", (0, 0, 0.2)), ("left_crate", (1, 2, 0.5)),
                      ("right_crate", (-1, 2, 0.5))):
        body = model.body(f"{name}/base")
        assert body.jntnum[0] == 1
        assert model.jnt_type[body.jntadr[0]] == mujoco.mjtJoint.mjJNT_FREE
        assert data.xpos[body.id] == pytest.approx(xyz)
    for name, yaw in (("left_crate", 1.57), ("right_crate", -1.57)):
        body = model.body(f"{name}/base")
        assert model.geom_type[body.geomadr[0]] == mujoco.mjtGeom.mjGEOM_MESH
        # The two instances face opposite directions.
        assert data.xmat[body.id].reshape(3, 3)[:, 0] == pytest.approx(
            (math.cos(yaw), math.sin(yaw), 0), abs=2e-6)


def test_scene_robot_rotation_matches_gz_math(layout, capsys):
    xml, _ = _emit(layout, capsys)
    model = mujoco.MjModel.from_xml_path(str(xml))
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    actual = data.xquat[model.body("robot/base").id]
    rpy = (0.3, 0.2, 0.1)
    with capsys.disabled():
        expected = _reference_quat(rpy)
    # q and -q represent the same rotation.
    assert min(np.linalg.norm(actual - expected), np.linalg.norm(actual + expected)) < 1e-6

    stage = Usd.Stage.CreateInMemory()
    rotate = UsdGeom.Xform.Define(stage, "/Robot").AddRotateXYZOp()
    rotate.Set(Gf.Vec3f(*map(math.degrees, rpy)))
    q = rotate.GetOpTransform(Usd.TimeCode.Default()).ExtractRotationQuat()
    isaac = np.array([q.GetReal(), *q.GetImaginary()])
    assert min(np.linalg.norm(isaac - expected), np.linalg.norm(isaac + expected)) < 1e-8


def test_scene_directional_and_spot_lights(layout, capsys, load_mjcf):
    xml, _ = _emit(layout, capsys)
    model = load_mjcf(xml)
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    assert model.nlight == 2
    sun = model.light("sun").id
    lamp = model.light("lamp").id
    assert model.light_type[sun] == mujoco.mjtLightType.mjLIGHT_DIRECTIONAL
    assert model.light_type[lamp] == mujoco.mjtLightType.mjLIGHT_SPOT
    assert data.light_xpos[sun] == pytest.approx((0, 0, 5))
    assert data.light_xpos[lamp] == pytest.approx((1, 0, 3))
    assert data.light_xdir[sun] == pytest.approx((-math.sin(0.4), 0, -math.cos(0.4)),
                                                abs=1e-6)
    # R_y(0.1) R_x(0.2) applied to local -Z.
    assert data.light_xdir[lamp] == pytest.approx(
        (-math.sin(0.1)*math.cos(0.2), math.sin(0.2), -math.cos(0.1)*math.cos(0.2)),
        abs=1e-6)
    assert model.light_diffuse[sun] == pytest.approx((1, 1, 1))
    assert model.light_diffuse[lamp] == pytest.approx((1, 0.9, 0.8))
    assert model.light_castshadow[sun] and not model.light_castshadow[lamp]
    assert model.light_cutoff[lamp] == pytest.approx(math.degrees(1.0 / 2))


def test_scene_point_light_warns_and_records_loss(layout, capsys, load_mjcf):
    layout.write_text(layout.read_text().replace('type = "directional"', 'type = "point"')
                      .replace("ground = true", "ground = false"))
    xml, warning = _emit(layout, capsys)
    assert not np.any(load_mjcf(xml).geom_type == mujoco.mjtGeom.mjGEOM_PLANE)
    assert any("sun" in line and "point" in line for line in warning.splitlines())
    report = json.loads((xml.parent / "conversion_report.json").read_text())
    assert report["target"] == "mujoco"
    losses = [entry for entry in report["entries"] if entry["kind"] == "light"]
    assert len(losses) == 1
    loss = losses[0]
    assert (loss["name"], loss["value"]) == ("sun", "point")
    assert loss["status"] in ("approximated", "unsupported") and loss["reason"]


def test_scene_rejects_invalid_referenced_model(layout, capsys):
    crate = layout.parent / "sim_asset/props/crate.urdf"
    crate.write_text('<robot name="crate"><link name="massless_base"/></robot>')
    rc, captured = _convert(layout, capsys)
    assert rc == 1
    assert "massless_base" in captured.err and "inertial" in captured.err
    assert not captured.out
    assert not list((layout.parent / "out").rglob("*.xml"))


def test_scene_compile_failure_prevents_publication(layout, capsys, monkeypatch):
    compile_spec = mujoco.MjSpec.compile

    def fail_for_scene(spec, *args, **kwargs):
        if spec.lights:
            raise ValueError("assembled scene failed to compile")
        return compile_spec(spec, *args, **kwargs)

    monkeypatch.setattr(mujoco.MjSpec, "compile", fail_for_scene)
    rc, captured = _convert(layout, capsys)
    assert rc == 1
    assert "assembled scene failed to compile" in captured.err
    assert not captured.out
    assert not list((layout.parent / "out").rglob("*.xml"))
