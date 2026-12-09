"""Observe the converted model's sensors through Gazebo Transport in server-only mode."""

import json
import math
import os
from pathlib import Path
import re
import signal
import subprocess
import time
import tomllib
import uuid

import pytest

from asset_converter.convert import convert_model


SENSORS = Path(__file__).resolve().parents[1] / "fixtures" / "gazebo" / "sensors.toml"
RENDER_SYSTEM = """
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>"""


def _echo(server, env, topic, count):
    # The CLI needs to discover the publisher before it can decode its message.
    deadline = time.monotonic() + 30
    while server.poll() is None and time.monotonic() < deadline:
        topics = subprocess.run(
            ["gz", "topic", "-l"], env=env, capture_output=True, text=True, check=True, timeout=5,
        )
        if topic in topics.stdout.splitlines():
            return subprocess.run(
                ["gz", "topic", "-e", "-t", topic, "-n", str(count)],
                env=env, capture_output=True, text=True, check=True, timeout=20,
            ).stdout
        time.sleep(0.2)
    raise RuntimeError(f"{topic} was not advertised (gz sim exit code {server.poll()})")


def _sample_model(product, entry, count, tmp_path):
    model = product.parent.name
    render = entry["type"] != "imu"
    world = tmp_path / "stationary.sdf"
    world.write_text(f"""<sdf version="1.10">
  <world name="stationary">
    <gravity>0 0 -9.81</gravity>
    <physics name="1ms" type="ignored"><max_step_size>0.001</max_step_size></physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    {RENDER_SYSTEM if render else ""}
    <include><uri>model://{model}</uri><static>true</static></include>
  </world>
</sdf>""")
    env = {
        **os.environ, "GZ_PARTITION": uuid.uuid4().hex,
        "GZ_SIM_RESOURCE_PATH": str(product.parent.parent),
    }
    command = ["gz", "sim", "-s", "-r", "-v", "3"]
    if render:
        command.append("--headless-rendering")
    topic = f"/{model}/{entry['name']}"
    if entry["type"] == "3d_lidar":
        topic += "/points"
    log = tmp_path / "server.log"
    with log.open("w") as output, subprocess.Popen(
        [*command, world], env=env, stdout=output, stderr=subprocess.STDOUT,
        start_new_session=True,
    ) as server:
        try:
            return _echo(server, env, topic, count)
        except (RuntimeError, subprocess.SubprocessError) as exc:
            diagnostic = log.read_text(errors="replace")
            # Skip only for renderer initialization errors. Gazebo can also log
            # benign EGL warnings while successfully using a different device.
            failure = re.search(
                r"Unable to create (?:the |a )?rendering window"
                r"|Could not create (?:an? )?(?:EGL|GLX) context"
                r"|RenderingAPIException[^\n]*EGL_NOT_INITIALIZED",
                diagnostic, re.IGNORECASE,
            )
            if render and failure:
                pytest.skip(f"OGRE2 headless rendering unavailable: {failure[0]}")
            pytest.fail(f"{topic}: {exc}\n{getattr(exc, 'stderr', '')}\n{diagnostic[-4000:]}")
        finally:
            # gz sim may leave a child server behind if only the launcher is stopped.
            try:
                os.killpg(server.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass


@pytest.fixture
def sample_sensor(gazebo_model, tmp_path):
    with SENSORS.open("rb") as stream:
        entries = tomllib.load(stream)

    def sample(kind, count=1):
        # Convert one sensor per server so a broken camera cannot prevent another
        # sensor from publishing. The fixture's fields are TOML strings and numbers.
        entry, = [sensor for sensor in entries["sensor"] if sensor["type"] == kind]
        config = tmp_path / "sensors.toml"
        config.write_text(
            f'schema_version = "{entries["schema_version"]}"\n[[sensor]]\n'
            + "\n".join(f"{key} = {json.dumps(value)}" for key, value in entry.items())
        )
        product = convert_model("gazebo", gazebo_model, tmp_path / "out", sensors=config)
        return entry, _sample_model(product, entry, count, tmp_path)

    return sample


def _field(message, name):
    match = re.search(rf"^{name}: (\S+)$", message, re.MULTILINE)
    assert match is not None, f"Gazebo message has no {name} field"
    return match[1]


def _assert_stationary_imu_window(messages, count, update_rate_hz):
    samples = re.split(r"^header \{", messages, flags=re.MULTILINE)[1:]
    assert len(samples) >= count
    times_ns = []
    for sample in samples[:count]:
        acceleration, = re.findall(r"^linear_acceleration \{([^}]*)\}", sample, re.MULTILINE)
        # Protobuf text omits zero-valued scalar components.
        axes = dict(re.findall(r"\b([xyz]): (\S+)", acceleration))
        assert [float(axes.get(axis, 0)) for axis in "xyz"] == pytest.approx([0, 0, 9.81], abs=0.05)

        stamp, = re.findall(r"\bstamp \{([^}]*)\}", sample)
        parts = dict(re.findall(r"\b(sec|nsec): (\d+)", stamp))
        times_ns.append(int(parts.get("sec", 0)) * 1_000_000_000 + int(parts.get("nsec", 0)))
    assert all(later > earlier for earlier, later in zip(times_ns, times_ns[1:]))
    # Subscription can begin between scheduled updates. Measure eight full
    # periods after the first interval, within one physics step over the window.
    elapsed_ns = times_ns[-1] - times_ns[1]
    expected_ns = (count - 2) * 1_000_000_000 / update_rate_hz
    assert elapsed_ns == pytest.approx(expected_ns, abs=1_000_000)


def test_stationary_imu_publishes_gravity_at_configured_rate(sample_sensor):
    count = 10
    imu, messages = sample_sensor("imu", count=count)
    _assert_stationary_imu_window(messages, count, imu["update_rate_hz"])


def _imu_message(stamp_ns, gravity_z=9.81):
    return (
        "header {\n  stamp {\n    sec: 1\n"
        f"    nsec: {stamp_ns}\n"
        "  }\n}\nlinear_acceleration {\n"
        f"  z: {gravity_z}\n"
        "}\n"
    )


def test_stationary_imu_uses_first_ten_messages_when_eleven_arrive():
    messages = "".join(_imu_message(i * 8_000_000) for i in range(10))
    # The extra sample is late and has no gravity signal.
    messages += _imu_message(88_000_000, gravity_z=0)
    _assert_stationary_imu_window(messages, count=10, update_rate_hz=125)


def test_stationary_imu_rejects_fewer_than_ten_messages():
    # Drop an interior sample to keep 64 ms between the second and final timestamps.
    messages = "".join(_imu_message(i * 8_000_000) for i in range(10) if i != 5)
    with pytest.raises(AssertionError):
        _assert_stationary_imu_window(messages, count=10, update_rate_hz=125)


def test_stationary_imu_rejects_bad_gravity_in_first_ten_messages():
    messages = "".join(_imu_message(i * 8_000_000) for i in range(9))
    messages += _imu_message(72_000_000, gravity_z=0)
    with pytest.raises(AssertionError):
        _assert_stationary_imu_window(messages, count=10, update_rate_hz=125)


def test_stationary_imu_rejects_wrong_update_rate():
    messages = "".join(_imu_message(i * 10_000_000) for i in range(10))
    with pytest.raises(AssertionError):
        _assert_stationary_imu_window(messages, count=10, update_rate_hz=125)


def test_planar_lidar_publishes_configured_scan(sample_sensor):
    lidar, scan = sample_sensor("2d_lidar")
    samples = lidar["samples"]
    assert int(_field(scan, "count")) == samples
    assert len(re.findall(r"^ranges: \S+$", scan, re.MULTILINE)) == samples
    # The full-turn fixture specifies the wrap boundary. The last ray is one
    # sample before it, so the published scan contains no duplicate endpoint.
    step = math.tau / samples
    assert float(_field(scan, "angle_min")) == pytest.approx(lidar["min_angle_rad"])
    assert float(_field(scan, "angle_max")) == pytest.approx(lidar["max_angle_rad"] - step)
    assert float(_field(scan, "angle_step")) == pytest.approx(step)
    assert float(_field(scan, "range_min")) == pytest.approx(lidar["range_min_m"])
    assert float(_field(scan, "range_max")) == pytest.approx(lidar["range_max_m"])


def test_3d_lidar_publishes_configured_point_cloud(sample_sensor):
    lidar, cloud = sample_sensor("3d_lidar")
    assert int(_field(cloud, "height")) == lidar["channels"]
    assert int(_field(cloud, "width")) == lidar["samples"]


@pytest.mark.parametrize("kind", ["camera", "depth_camera"])
def test_camera_publishes_configured_image(sample_sensor, kind):
    camera, image = sample_sensor(kind)
    assert int(_field(image, "width")) == camera["width_px"]
    assert int(_field(image, "height")) == camera["height_px"]
    assert re.search(r'^data: "[^"]', image, re.MULTILINE) is not None, "empty image payload"
