import math

import mujoco
import pytest

from asset_converter.backends.mujoco import convert_urdf


def _toml(tmp_path, name, tables):
    path = tmp_path / f"{name}.toml"
    path.write_text('schema_version = "1.0"\n' + tables)
    return path


def _joint_urdf(tmp_path, kind):
    # The COM lies on the joint axis. A horizontal slide also feels no
    # generalized gravity force, so both servos run without an external load.
    path = tmp_path / "joint.urdf"
    path.write_text(f"""<robot name="joint_test">
      <link name="world"/>
      <link name="load">
        <inertial><mass value="1"/>
          <inertia ixx="0.25" iyy="0.25" izz="0.25" ixy="0" ixz="0" iyz="0"/>
        </inertial>
      </link>
      <joint name="axis" type="{kind}">
        <parent link="world"/><child link="load"/><axis xyz="1 0 0"/>
        <limit lower="-8" upper="8" effort="100" velocity="10"/>
      </joint>
    </robot>""")
    return path


def _driven_model(tmp_path, load_mjcf, mode, settings, kind="revolute"):
    actuation = _toml(tmp_path, "actuation", (
        f'[[joint]]\njoint = "axis"\nmode = "{mode}"\n{settings}\n'
    ))
    path = convert_urdf(_joint_urdf(tmp_path, kind), tmp_path / "out", actuation=actuation)
    return load_mjcf(path)


@pytest.mark.parametrize("kind", ["revolute", "prismatic"])
def test_position_servo_converges_to_half_unit(tmp_path, load_mjcf, kind):
    model = _driven_model(tmp_path, load_mjcf, "position", "kp_Nm_rad = 32\nkd_Nms_rad = 6", kind)
    data = mujoco.MjData(model)
    data.ctrl[0] = 0.5  # rad for the hinge, m for the slide
    data.qvel[0] = 1
    mujoco.mj_step(model, data)
    # Both gains contribute on the first step, even if a wrong gain would
    # eventually reach the same target. The slide's stiffness is in N/m.
    assert data.qfrc_actuator[0] == pytest.approx(32 * 0.5 - 6 * 1)
    mujoco.mj_step(model, data, nstep=1000)
    assert data.qpos[0] == pytest.approx(0.5, abs=0.01)


def test_velocity_servo_reaches_two_rad_per_second(tmp_path, load_mjcf):
    model = _driven_model(tmp_path, load_mjcf, "velocity", "kv_Nms_rad = 4")
    data = mujoco.MjData(model)
    data.ctrl[0] = 2
    mujoco.mj_step(model, data, nstep=500)
    assert data.qvel[0] == pytest.approx(2, abs=0.01)


@pytest.mark.parametrize("kv", [2, 4])
def test_velocity_damping_torque_scales_with_kv(tmp_path, load_mjcf, kv):
    model = _driven_model(tmp_path, load_mjcf, "velocity", f"kv_Nms_rad = {kv}")
    data = mujoco.MjData(model)
    data.qvel[0] = 1  # 1 rad/s against a zero velocity command
    mujoco.mj_step(model, data)
    assert data.qfrc_actuator[0] == pytest.approx(-kv)


def test_effort_torque_accelerates_joint_and_armature(tmp_path, load_mjcf):
    model = _driven_model(tmp_path, load_mjcf, "effort", "[joint.extras]\narmature_kgm2 = 0.15")
    data = mujoco.MjData(model)
    assert model.nu == 1
    data.ctrl[0] = 1  # N·m
    mujoco.mj_step(model, data)
    assert data.qacc[0] == pytest.approx(1 / (0.25 + 0.15))


def test_prismatic_effort_motor_accelerates_load_along_x(tmp_path, load_mjcf):
    model = _driven_model(tmp_path, load_mjcf, "effort", "", kind="prismatic")
    data = mujoco.MjData(model)
    data.ctrl[0] = 2  # N applied to the 1 kg load
    mujoco.mj_step(model, data, nstep=10)
    assert data.qacc[0] == pytest.approx(2.0)
    distance = data.qpos[0]
    assert distance > 0
    mujoco.mj_forward(model, data)
    assert data.body("load").xpos == pytest.approx([distance, 0, 0])


@pytest.mark.parametrize(("friction", "tolerance"), [(0.1, 0.08), (1.0, 0.003)],
                         ids=["slides", "holds"])
def test_block_friction_on_incline(tmp_path, friction, tolerance):
    urdf = tmp_path / "block.urdf"
    urdf.write_text("""<robot name="block_test"><link name="block">
      <collision><geometry><box size="0.2 0.2 0.1"/></geometry></collision>
      <inertial><mass value="1"/>
        <inertia ixx="0.004167" iyy="0.004167" izz="0.006667" ixy="0" ixz="0" iyz="0"/>
      </inertial>
    </link></robot>""")
    contact = _toml(tmp_path, "contact", f'[[link]]\nlink = "block"\nfriction = {friction}\n')
    path = convert_urdf(urdf, tmp_path / "out", contact=contact)

    # Add only the environment. MuJoCo combines equal-priority sliding
    # coefficients by max, so the plane leaves the block's coefficient in control.
    spec = mujoco.MjSpec.from_file(str(path))
    pitch = math.radians(20)
    spec.worldbody.add_geom(type=mujoco.mjtGeom.mjGEOM_PLANE, size=[0, 0, 0.1],
                            friction=[0, 0, 0])
    model = spec.compile()
    data = mujoco.MjData(model)
    # Work in the ramp frame: x points downhill and z is the surface normal.
    downhill = 9.81 * math.sin(pitch)
    normal = 9.81 * math.cos(pitch)
    model.opt.gravity[:] = [downhill, 0, -normal]
    model.opt.cone = mujoco.mjtCone.mjCONE_ELLIPTIC
    data.qpos[2] += 0.05  # half the box height; keep its imported orientation
    model.opt.timestep = 0.002
    mujoco.mj_step(model, data, nstep=500)
    assert data.qpos[2] == pytest.approx(0.05, abs=0.003)
    # From rest after one second: x = a*t²/2, or zero below static friction.
    expected_x = 0.5 * max(0, downhill - friction * normal)
    assert data.qpos[0] == pytest.approx(expected_x, abs=tolerance)


def test_stationary_imu_reads_gravity_and_zero_angular_velocity(tmp_path, load_mjcf):
    sensors = _toml(tmp_path, "sensors", """
        [[sensor]]
        name = "load_imu"
        type = "imu"
        link = "load"
        update_rate_hz = 100
    """)
    path = convert_urdf(_joint_urdf(tmp_path, "revolute"), tmp_path / "out", sensors=sensors)
    model = load_mjcf(path)
    data = mujoco.MjData(model)
    mujoco.mj_step(model, data, nstep=50)
    for kind, expected in (
        (mujoco.mjtSensor.mjSENS_ACCELEROMETER, [0, 0, 9.81]),
        (mujoco.mjtSensor.mjSENS_GYRO, [0, 0, 0]),
    ):
        ids = [i for i, sensor_type in enumerate(model.sensor_type) if sensor_type == kind]
        assert len(ids) == 1, f"Expected one {kind.name} for load_imu, found {len(ids)}"
        assert data.sensor(ids[0]).data == pytest.approx(expected, abs=1e-3)
