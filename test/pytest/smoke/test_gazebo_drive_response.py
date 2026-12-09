"""Command the converted drives and measure their motion in a server-only world."""

import os
from pathlib import Path
import re
import signal
import subprocess
import sys
import time
import uuid
import xml.etree.ElementTree as ET

import pytest


FIXTURES = Path(__file__).resolve().parents[1] / "fixtures" / "gazebo_drive"
STATE = "/world/drive_test/model/rotor/joint_state"


def test_sdformat_preserves_hyphenated_joint_name():
    parsed = subprocess.run(
        ["gz", "sdf", "-p", FIXTURES / "rotor.urdf"],
        capture_output=True, text=True, check=True, timeout=10,
    )
    joints = ET.fromstring(parsed.stdout).findall("model/joint")
    assert [joint.get("name") for joint in joints] == ["rotor-shaft"]


def _joint_states(output, count):
    joints = re.findall(r"^joint \{\n(.*?)^\}", output, re.MULTILINE | re.DOTALL)
    assert len(joints) == count, output[-2000:]
    samples = []
    for joint in joints:
        assert re.search(r'^  name: "rotor-shaft"$', joint, re.MULTILINE), joint
        axis = re.search(r"^  axis1 \{\n(.*?)^  \}", joint, re.MULTILINE | re.DOTALL)
        assert axis, joint
        fields = dict(re.findall(r"^    (position|velocity): (\S+)$", axis[1], re.MULTILINE))
        # Protobuf text omits scalar fields at their default value of zero.
        samples.append((float(fields.get("position", 0)), float(fields.get("velocity", 0))))
    return samples


def _drive_response(tmp_path, mode, gains, command=None, target=None):
    deadline = time.monotonic() + 27
    out = tmp_path / "models"
    env = {**os.environ, "GZ_PARTITION": uuid.uuid4().hex, "GZ_SIM_RESOURCE_PATH": str(out)}

    def run(*args):
        remaining = deadline - time.monotonic()
        assert remaining > 0, f"Timed out waiting for {args}"
        result = subprocess.run(args, env=env, capture_output=True, text=True, timeout=remaining)
        assert result.returncode == 0, f"{args}\n{result.stderr}\n{result.stdout[-2000:]}"
        return result.stdout

    def sample(count):
        output = run("gz", "topic", "-e", "-t", STATE, "-n", str(count))
        return _joint_states(output, count)

    config = tmp_path / "actuation.toml"
    config.write_text(
        'schema_version = "1.0"\n[[joint]]\njoint = "rotor-shaft"\n'
        f'mode = "{mode}"\n{gains}\n'
    )
    run(
        sys.executable, "-m", "asset_converter", "model", FIXTURES / "rotor.urdf",
        "--target", "gazebo", "--actuation", config, "-o", out,
    )

    log = tmp_path / "server.log"
    with log.open("w") as stream, subprocess.Popen(
        ["gz", "sim", "-s", "-r", FIXTURES / "world.sdf"],
        env=env, stdout=stream, stderr=subprocess.STDOUT, start_new_session=True,
    ) as server:
        try:
            while STATE not in run("gz", "topic", "-l").splitlines():
                assert server.poll() is None, "gz sim exited before advertising joint state"
                time.sleep(0.1)
            if command is not None:
                # Seeing the included model's joint at rest also establishes readiness.
                assert sample(1)[0] == pytest.approx((0, 0), abs=1e-6)
                topic = f"/model/rotor/joint/rotor-shaft/{command}"
                run("gz", "topic", "-t", topic, "-m", "gz.msgs.Double", "-p", f"data: {target}")
            # JointStatePublisher emits once per 10 ms physics step.
            return sample(151)
        except (AssertionError, subprocess.SubprocessError) as exc:
            exc.add_note(f"gz sim output:\n{log.read_text(errors='replace')[-4000:]}")
            raise
        finally:
            # The gz launcher can spawn a separate server process.
            try:
                os.killpg(server.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass


def test_position_drive_converges_to_target(tmp_path):
    target = 0.7
    samples = _drive_response(
        tmp_path, "position", "kp_Nm_rad = 8\nkd_Nms_rad = 1.6", "0/cmd_pos", target,
    )
    for position, velocity in samples[-20:]:
        assert position == pytest.approx(target, abs=0.03)
        assert abs(velocity) < 0.05


def test_velocity_drive_reaches_target_speed(tmp_path):
    target = -1.2
    samples = _drive_response(tmp_path, "velocity", "kv_Nms_rad = 2", "cmd_vel", target)
    for _, velocity in samples[-20:]:
        assert velocity == pytest.approx(target, abs=0.06)


@pytest.mark.parametrize(("mode", "gains"), [
    pytest.param("position", "kp_Nm_rad = 8\nkd_Nms_rad = 1.6", id="position"),
    pytest.param("velocity", "kv_Nms_rad = 2", id="velocity"),
])
def test_drive_stays_at_rest_without_command(tmp_path, mode, gains):
    for position, velocity in _drive_response(tmp_path, mode, gains):
        assert (position, velocity) == pytest.approx((0, 0), abs=1e-6)


@pytest.mark.parametrize("direction", [1, -1], ids=["positive", "negative"])
def test_effort_drive_accelerates_joint(tmp_path, direction):
    samples = _drive_response(tmp_path, "effort", "", "cmd_force", direction * 0.1)
    start, middle, end = (samples[index][1] for index in (0, 75, 150))
    assert direction * (middle - start) > 0.3
    assert direction * (end - middle) > 0.3
