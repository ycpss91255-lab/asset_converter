from pathlib import Path
from types import SimpleNamespace

import pytest

from asset_converter.backends import BACKENDS
from asset_converter.cli import main
from asset_converter.ir.errors import IRError
from asset_converter.ir.model import Pose
from asset_converter.ir.scene import Scene


_EXAMPLE = Path(__file__).resolve().parents[1] / "fixtures" / "scene" / "layout.toml"


@pytest.fixture
def scene_file(tmp_path):
    root = tmp_path / "sim_asset"
    for model in ("robots/arm.urdf", "props/crate.urdf"):
        path = root / model
        path.parent.mkdir(parents=True)
        path.write_text('<robot name="model"><link name="base"/></robot>')
    scene = tmp_path / "scenes" / "layout.toml"
    scene.parent.mkdir()
    scene.write_bytes(_EXAMPLE.read_bytes())
    return scene, root


def _load(scene, root):
    # Import here so a missing frontend does not abort collection of the CLI tests.
    from asset_converter.frontends.scene_toml import load_scene

    return load_scene(scene, packages={"sim_asset": root})


def _replace(scene, old, new):
    text = scene.read_text()
    assert text.count(old) == 1, old
    scene.write_text(text.replace(old, new))


def test_load_scene_preserves_ir_and_is_deterministic(scene_file):
    scene, root = scene_file
    ir = _load(scene, root)
    assert isinstance(ir, Scene)
    assert ir == _load(scene, root)
    assert ir.ground is True
    assert ir.physics.gravity == (0.25, -0.5, -3.7)
    assert ir.physics.step_s == 0.004
    assert Path(ir.robot.model).parts[-2:] == ("robots", "arm.urdf")
    assert ir.robot.pose == Pose((0, 0, 0.2), (0.3, 0.2, 0.1))
    left, right = ir.objects
    assert (left.name, right.name) == ("left_crate", "right_crate")
    assert Path(left.model).parts[-2:] == ("props", "crate.urdf")
    assert left.model == right.model
    assert left.pose == Pose((1, 2, 0.5), (0, 0, 1.57))
    assert right.pose == Pose((-1, 2, 0.5), (0, 0, -1.57))
    sun, lamp = ir.lights
    assert (sun.name, sun.type) == ("sun", "directional")
    assert sun.pose == Pose((0, 0, 5), (0, 0.4, 0))
    assert sun.color_rgb == (1, 1, 1)
    assert sun.cast_shadows is True
    assert sun.outer_angle_rad is None
    assert (lamp.name, lamp.type) == ("lamp", "spot")
    assert lamp.pose == Pose((1, 0, 3), (0.2, 0.1, 0))
    assert lamp.color_rgb == (1, 0.9, 0.8)
    assert lamp.cast_shadows is False
    assert lamp.outer_angle_rad == 1.0


def test_load_scene_accepts_point_light(scene_file):
    scene, root = scene_file
    _replace(scene, 'type = "directional"', 'type = "point"')
    assert _load(scene, root).lights[0].type == "point"


@pytest.mark.parametrize(("original", "duplicate", "field"), [
    ("right_crate", "left_crate", "objects[1].name"),
    ("lamp", "sun", "light[1].name"),
    ("lamp", "right_crate", "light[1].name"),
], ids=["two-objects", "two-lights", "object-and-light"])
def test_load_scene_rejects_duplicate_names(scene_file, original, duplicate, field):
    scene, root = scene_file
    _replace(scene, f'name = "{original}"', f'name = "{duplicate}"')
    with pytest.raises(IRError) as exc:
        _load(scene, root)
    assert exc.value.field == field


@pytest.mark.parametrize(("anchor", "key", "section"), [
    ("schema = 1", "isaac", ""),
    ("[physics]", "substeps", "physics"),
    ("[environment]", "skybox", "environment"),
    ("[robot]", "armature", "robot"),
    ('name = "right_crate"', "mass", "objects[1]"),
    ('name = "lamp"', "intensity", "light[1]"),
])
def test_load_scene_rejects_unknown_keys(scene_file, anchor, key, section):
    scene, root = scene_file
    _replace(scene, anchor, f"{anchor}\n{key} = 1")
    with pytest.raises(ValueError) as exc:
        _load(scene, root)
    assert key in str(exc.value)
    if section:
        assert section in str(exc.value)


@pytest.mark.parametrize(("old", "new", "parent", "field"), [
    ("schema = 1", "", "", "schema"),
    ("schema = 1", "schema = 2", "", "schema"),
    ("schema = 1", "schema = true", "", "schema"),
    ("schema = 1", 'schema = "1"', "", "schema"),
    ("[physics]\ngravity = [0.25, -0.5, -3.7]\nstep_s = 0.004", "physics = false", "", "physics"),
    ('model = "robots/arm.urdf"', "", "robot", "model"),
    ('name = "right_crate"', "", "objects[1]", "name"),
    ('name = "right_crate"', 'name = ""', "objects[1]", "name"),
    ("xyz = [-1, 2, 0.5]", "xyz = [-1, 2]", "objects[1].pose", "xyz"),
    ("rpy = [0, 0, -1.57]", "rpy = [0, 0, -1.57], yaw = 1", "objects[1].pose", "yaw"),
    ("rpy = [0.3, 0.2, 0.1]", "rpy = [true, 0.2, 0.1]", "robot.pose", "rpy"),
    ("ground = true", 'ground = "true"', "environment", "ground"),
    ("gravity = [0.25, -0.5, -3.7]", "gravity = [0, nan, -3.7]", "physics", "gravity"),
    ("step_s = 0.004", "step_s = 0", "physics", "step_s"),
    ('type = "directional"', 'type = "area"', "light[0]", "type"),
    ("color_rgb = [1, 0.9, 0.8]", "color_rgb = [1, 0.9]", "light[1]", "color_rgb"),
    ("cast_shadows = false", "cast_shadows = 0", "light[1]", "cast_shadows"),
    ("outer_angle_rad = 1.0", "", "light[1]", "outer_angle_rad"),
    ("outer_angle_rad = 1.0", 'outer_angle_rad = "1"', "light[1]", "outer_angle_rad"),
    ('type = "spot"', 'type = "directional"', "light[1]", "outer_angle_rad"),
    ('type = "spot"', 'type = "point"', "light[1]", "outer_angle_rad"),
])
def test_load_scene_reports_invalid_field(scene_file, old, new, parent, field):
    scene, root = scene_file
    _replace(scene, old, new)
    with pytest.raises(ValueError) as exc:
        _load(scene, root)
    assert field in str(exc.value)
    if parent:
        assert parent in str(exc.value)


@pytest.mark.parametrize("target", ["isaac", "gazebo", "mujoco"])
def test_scene_cli_passes_resolved_models_to_target(scene_file, target, capsys, monkeypatch):
    scene, root = scene_file
    _replace(scene, '"robots/arm.urdf"', '"package://robots/arm.urdf"')
    out = scene.parent / "out"

    def emit(layout, output, packages):
        assert packages == {"robots": root / "robots", "sim_asset": root}
        assert Path(layout.robot.model) == root / "robots" / "arm.urdf"
        assert Path(layout.objects[0].model) == root / "props" / "crate.urdf"
        assert Path(output) == out
        return out / "product"

    monkeypatch.setitem(BACKENDS, target, SimpleNamespace(emit_scene=emit))
    rc = main(["scene", str(scene), "--target", target, "-o", str(out),
               "--package", f"robots={root / 'robots'}", "--package", f"sim_asset={root}"])
    captured = capsys.readouterr()
    assert rc == 0, captured.err
    assert captured.out.strip() == str(out / "product")


@pytest.mark.parametrize("target", ["isaac", "gazebo"])
def test_scene_cli_reports_emitter_failure(scene_file, target, capsys, monkeypatch):
    def fail(scene, output, packages):
        raise ValueError(f"{target} scene failed")

    monkeypatch.setitem(BACKENDS, target, SimpleNamespace(emit_scene=fail))
    scene, root = scene_file
    _replace(scene, '"robots/arm.urdf"', '"package://robots/arm.urdf"')
    out = scene.parent / "out"
    rc = main(["scene", str(scene), "--target", target, "-o", str(out),
               "--package", f"robots={root / 'robots'}", "--package", f"sim_asset={root}"])
    captured = capsys.readouterr()
    assert rc == 1
    assert captured.err == f"error: {target} scene failed\n"
    assert captured.out == ""
    assert not out.exists()


def test_scene_cli_accepts_relative_models_at_mount_root(scene_file, monkeypatch, capsys):
    scene, root = scene_file
    (root / "layout.toml").write_bytes(scene.read_bytes())
    monkeypatch.chdir(root)

    def emit(layout, output, packages):
        assert Path(layout.robot.model) == root / "robots" / "arm.urdf"
        assert Path(layout.objects[0].model) == root / "props" / "crate.urdf"
        return Path(output) / "product"

    monkeypatch.setitem(BACKENDS, "gazebo", SimpleNamespace(emit_scene=emit))
    rc = main(["scene", "layout.toml", "--target", "gazebo", "-o", "out"])
    captured = capsys.readouterr()
    assert rc == 0, captured.err
    assert captured.out.strip() == "out/product"


@pytest.mark.parametrize(("old", "new", "diagnostic"), [
    ("schema = 1", "schema = [", "layout.toml"),
    ("outer_angle_rad = 1.0", "", "outer_angle_rad"),
])
def test_scene_cli_validates_toml_before_dispatch(scene_file, old, new, diagnostic, capsys):
    scene, root = scene_file
    _replace(scene, old, new)
    out = scene.parent / "out"
    rc = main(["scene", str(scene), "--target", "gazebo", "-o", str(out),
               "--package", f"sim_asset={root}"])
    captured = capsys.readouterr()
    assert rc == 1, captured.err
    assert diagnostic in captured.err
    assert "not implemented" not in captured.err
    assert captured.out == ""
    assert not out.exists()


@pytest.mark.parametrize("target", ["isaac", "gazebo", "mujoco"])
def test_scene_cli_rejects_missing_model_before_dispatch(scene_file, target, capsys):
    scene, root = scene_file
    _replace(scene, 'name = "right_crate"\nmodel = "props/crate.urdf"',
             'name = "right_crate"\nmodel = "missing.urdf"')
    # A file beside the scene cannot satisfy a reference relative to the mount root.
    (scene.parent / "missing.urdf").write_bytes((root / "props" / "crate.urdf").read_bytes())
    out = scene.parent / "out"
    rc = main(["scene", str(scene), "--target", target, "-o", str(out),
               "--package", f"sim_asset={root}"])
    captured = capsys.readouterr()
    assert rc == 1, captured.err
    assert "objects[1]" in captured.err and "model" in captured.err
    assert "missing.urdf" in captured.err
    assert "not implemented" not in captured.err
    assert captured.out == ""
    assert not out.exists()


def test_scene_cli_reports_unmapped_package(scene_file, capsys):
    scene, root = scene_file
    _replace(scene, '"robots/arm.urdf"', '"package://unmapped/arm.urdf"')
    rc = main(["scene", str(scene), "--target", "isaac", "-o", str(scene.parent / "out"),
               "--package", f"sim_asset={root}"])
    captured = capsys.readouterr()
    assert rc == 1, captured.err
    assert "robot" in captured.err and "model" in captured.err and "unmapped" in captured.err


@pytest.mark.parametrize(("options", "flag"), [
    (["-o", "out"], "--target"),
    (["--target", "isaac"], "-o"),
    (["--target", "unknown", "-o", "out"], "--target"),
    (["--target", "isaac", "-o", "out", "--package", "invalid"], "--package"),
])
def test_scene_cli_reports_usage_errors(options, flag, capsys):
    assert main(["scene", "layout.toml", *options]) == 2
    assert flag in capsys.readouterr().err
