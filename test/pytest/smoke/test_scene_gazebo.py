import math
import os
from contextlib import suppress
from importlib import import_module
from importlib.util import find_spec
from pathlib import Path
import signal
import subprocess
import time
import uuid
import xml.etree.ElementTree as ET

import pytest

from asset_converter.cli import main


LAYOUT = Path(__file__).resolve().parents[1] / "fixtures" / "scene" / "layout.toml"
SYSTEMS = {
    ("gz-sim-physics-system", "gz::sim::systems::Physics"),
    ("gz-sim-sensors-system", "gz::sim::systems::Sensors"),
    ("gz-sim-imu-system", "gz::sim::systems::Imu"),
    ("gz-sim-scene-broadcaster-system", "gz::sim::systems::SceneBroadcaster"),
}


@pytest.fixture
def layout(tmp_path):
    mount = tmp_path / "assets"
    scene = tmp_path / "layout.toml"
    toml = LAYOUT.read_text().replace("ground = true", "ground = false")
    for folder, source, model in [("robots", "arm", "robot"), ("props", "crate", "crate")]:
        directory = mount / folder / source
        directory.mkdir(parents=True)
        (directory / "model.config").write_text(
            f'<model><name>{model}</name><version>1</version>'
            '<sdf version="1.10">model.sdf</sdf></model>'
        )
        (directory / "model.sdf").write_text(
            f'<sdf version="1.10"><model name="{model}"><static>true</static>'
            f'<link name="{model}_base"><visual name="body"><geometry><box>'
            '<size>0.2 0.2 0.2</size></box></geometry></visual></link></model></sdf>'
        )
        toml = toml.replace(f"{folder}/{source}.urdf", f"{folder}/{source}/model.sdf")
    scene.write_text(toml + """
[[light]]
name = "bulb"
type = "point"
color_rgb = [0.1, 0.3, 0.5]
cast_shadows = false
""")
    return scene


def _convert(layout):
    return main(["scene", str(layout), "--target", "gazebo", "-o", str(layout.parent / "out"),
                 "--package", "sim_asset=assets"])


def _emit(layout, capsys):
    rc = _convert(layout)
    result = capsys.readouterr()
    assert rc == 0, result.err
    product = Path(result.out.strip()).resolve()
    assert product.is_relative_to(layout.parent / "out") and product.is_file(), result.out
    return product


def _numbers(element, path):
    value = element.findtext(path)
    assert value is not None, path
    return tuple(map(float, value.split()))


def test_gazebo_scene_output_matches_golden(layout, capsys, assert_golden_tree):
    product = _emit(layout, capsys)
    assert product == layout.parent / "out" / "scene.sdf"
    assert_golden_tree("scene-gazebo", product.parent, mount=layout.parent / "assets")


def test_scene_writes_model_includes_physics_and_world_systems(layout, capsys, output_bytes):
    product = _emit(layout, capsys)
    first = product.parent.rename(layout.parent / "first")
    product = _emit(layout, capsys)
    assert output_bytes(product.parent) == output_bytes(first)
    world = ET.parse(product).find("world")
    assert _numbers(world, "gravity") == pytest.approx((0.25, -0.5, -3.7))
    physics, = world.findall("physics")
    assert float(physics.findtext("max_step_size")) == pytest.approx(0.004)
    assert SYSTEMS <= {(p.get("filename"), p.get("name")) for p in world.findall("plugin")}
    assert world.findtext("plugin[@name='gz::sim::systems::Sensors']/render_engine") == "ogre2"

    # The robot can retain its source model's name without an include override.
    includes = {i.findtext("name", "robot"): i for i in world.findall("include")}
    expected = {"robot": (0, 0, 0.2, 0.3, 0.2, 0.1),
                "left_crate": (1, 2, 0.5, 0, 0, 1.57),
                "right_crate": (-1, 2, 0.5, 0, 0, -1.57)}
    assert includes.keys() == expected.keys()
    for name, pose in expected.items():
        assert includes[name].findtext("uri")
        assert _numbers(includes[name], "pose") == pytest.approx(pose)


def test_scene_writes_light_poses_colors_shadows_and_spot_angle(layout, capsys):
    world = ET.parse(_emit(layout, capsys)).find("world")
    lights = {light.get("name"): light for light in world.findall("light")}
    assert set(lights) == {"sun", "lamp", "bulb"}
    for name, kind, rgb, shadows in [
        ("sun", "directional", (1, 1, 1), True),
        ("lamp", "spot", (1, 0.9, 0.8), False),
        ("bulb", "point", (0.1, 0.3, 0.5), False),
    ]:
        light = lights[name]
        assert light.get("type") == kind
        assert _numbers(light, "diffuse")[:3] == pytest.approx(rgb)
        assert light.findtext("cast_shadows") in (("true", "1") if shadows else ("false", "0"))
        if kind != "point":
            # SDF's default direction is local -Z.
            direction = light.findtext("direction", "0 0 -1")
            assert tuple(map(float, direction.split())) == pytest.approx((0, 0, -1))
        if kind != "spot":
            assert light.find("spot") is None
    assert _numbers(lights["sun"], "pose") == pytest.approx((0, 0, 5, 0, 0.4, 0))
    assert _numbers(lights["lamp"], "pose") == pytest.approx((1, 0, 3, 0.2, 0.1, 0))
    assert float(lights["lamp"].findtext("spot/outer_angle")) == pytest.approx(1.0)


@pytest.mark.parametrize("ground", [False, True])
def test_emitted_world_loads_with_strict_sdformat(layout, capsys, monkeypatch, ground):
    if ground:
        layout.write_text(layout.read_text().replace("ground = false", "ground = true"))
    product = _emit(layout, capsys)
    # The Gazebo distro supplies its Python bindings as Ubuntu packages.
    monkeypatch.syspath_prepend("/usr/lib/python3/dist-packages")
    sdf = import_module("sdformat15" if find_spec("sdformat15") else "sdformat14")
    config = sdf.ParserConfig()
    config.set_unrecognized_elements_policy(sdf.EnforcementPolicy.ERR)
    config.set_deprecated_elements_policy(sdf.EnforcementPolicy.ERR)
    root = sdf.Root()
    root.load(str(product), config)
    world = root.world_by_index(0)
    models = {world.model_by_index(i).name(): world.model_by_index(i)
              for i in range(world.model_count())}
    for instance, link in [("robot", "robot_base"), ("left_crate", "crate_base"),
                           ("right_crate", "crate_base")]:
        assert models.pop(instance).link_by_name(link) is not None
    if ground:
        floor, = models.values()
        assert floor.static()
        assert any(floor.link_by_index(i).collision_count() for i in range(floor.link_count()))
    else:
        assert not models


@pytest.mark.parametrize("element", ["unknown_scene_element", "thread_pitch"])
def test_scene_cli_rejects_strict_parser_errors(layout, capsys, element):
    # Both inputs are well-formed model files. Only one parser policy is
    # exercised at a time, after the scene loader has resolved both paths.
    model = layout.parent / "assets" / "props" / "crate" / "model.sdf"
    if element == "thread_pitch":
        # SDFormat 1.10 deprecated joint/thread_pitch in favor of screw_thread_pitch.
        extra = ('<link name="slider"/><joint name="screw" type="screw">'
                 '<parent>crate_base</parent><child>slider</child>'
                 '<thread_pitch>1</thread_pitch><axis><xyz>0 0 1</xyz></axis></joint>')
    else:
        extra = "<unknown_scene_element/>"
    model.write_text(model.read_text().replace("</model>", extra + "</model>"))
    rc = _convert(layout)
    result = capsys.readouterr()
    assert rc == 1
    assert element in result.err
    assert result.out == ""


def test_headless_server_reports_object_pose(layout, capsys, monkeypatch):
    product = _emit(layout, capsys)
    world = ET.parse(product).find("world").attrib["name"]
    service = f"/world/{world}/scene/info"
    env = {**os.environ, "GZ_PARTITION": uuid.uuid4().hex}
    log = layout.parent / "server.log"
    with log.open("w") as stream, subprocess.Popen(
        ["gz", "sim", "-s", "-r", "--headless-rendering", product],
        env=env, stdout=stream, stderr=subprocess.STDOUT, start_new_session=True,
    ) as server:
        try:
            deadline = time.monotonic() + 30
            while time.monotonic() < deadline and server.poll() is None:
                services = subprocess.run(["gz", "service", "-l"], env=env, text=True,
                                          capture_output=True, check=True, timeout=5)
                if service in services.stdout.splitlines():
                    break
                time.sleep(0.2)
            else:
                pytest.fail(f"{service} unavailable\n{log.read_text(errors='replace')[-4000:]}")
            response = subprocess.run(
                ["gz", "service", "-s", service, "--reqtype", "gz.msgs.Empty",
                 "--reptype", "gz.msgs.Scene", "--timeout", "5000", "--req", ""],
                env=env, text=True, capture_output=True, check=True, timeout=10,
            )
        finally:
            with suppress(ProcessLookupError):
                os.killpg(server.pid, signal.SIGKILL)

    monkeypatch.syspath_prepend("/usr/lib/python3/dist-packages")
    from google.protobuf import text_format

    msgs = "gz.msgs11" if find_spec("gz.msgs11") else "gz.msgs10"
    scene = text_format.Parse(response.stdout, import_module(f"{msgs}.scene_pb2").Scene())
    crate, = [model for model in scene.model if model.name == "left_crate"]
    pos, rot = crate.pose.position, crate.pose.orientation
    assert (pos.x, pos.y, pos.z) == pytest.approx((1, 2, 0.5))
    sign = 1 if rot.w >= 0 else -1  # q and -q describe the same rotation.
    assert (rot.x, rot.y, rot.z, rot.w) == pytest.approx(
        (0, 0, sign * math.sin(1.57 / 2), sign * math.cos(1.57 / 2)), abs=1e-6,
    )
