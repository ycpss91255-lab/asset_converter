import dataclasses

import pytest

from asset_converter.ir.errors import IRError
from asset_converter.ir.model import (
    Drive,
    Inertial,
    Joint,
    JointLimit,
    Link,
    Pose,
    Robot,
    Sensor,
)


def _robot(**kw):
    links = kw.pop("links", (Link("base"), Link("wheel")))
    joints = kw.pop(
        "joints",
        (Joint("j", "continuous", "base", "wheel", axis=(0, 1, 0)),),
    )
    return Robot("r", links, joints, **kw)


def test_pose_defaults_and_frozen():
    p = Pose()
    assert p.xyz == (0.0, 0.0, 0.0) and p.rpy == (0.0, 0.0, 0.0)
    with pytest.raises(dataclasses.FrozenInstanceError):
        p.xyz = (1.0, 0.0, 0.0)


def test_pose_coerces_sequences_to_float_tuples():
    p = Pose(xyz=[1, 2, 3], rpy=[0, 0, 1])
    assert p.xyz == (1.0, 2.0, 3.0)
    assert all(isinstance(v, float) for v in p.xyz)


@pytest.mark.parametrize("xyz", [(1, 2), (1, 2, 3, 4), (1, 2, float("nan"))])
def test_pose_bad_xyz(xyz):
    with pytest.raises(IRError) as e:
        Pose(xyz=xyz)
    assert "xyz" in str(e.value)


def test_pose_bad_rpy_names_field():
    with pytest.raises(IRError) as e:
        Pose(rpy=(0, 0))
    assert "rpy" in str(e.value)


def test_inertial_valid():
    i = Inertial(mass=1.5, inertia=(1, 0, 0, 1, 0, 1))
    assert i.mass == 1.5 and i.com == (0.0, 0.0, 0.0)


@pytest.mark.parametrize("mass", [-1.0, float("inf")])
def test_inertial_bad_mass(mass):
    with pytest.raises(IRError):
        Inertial(mass=mass, inertia=(1, 0, 0, 1, 0, 1))


def test_inertial_zero_mass_ok():
    Inertial(mass=0.0, inertia=(0, 0, 0, 0, 0, 0))


def test_inertial_psd_tolerates_float_rounding():
    # singular-but-valid tensors can come out a few ulps negative
    Inertial(mass=1, inertia=(1, 0, 0, 1, 0, -1e-12))
    Inertial(mass=1, inertia=(1, 1 + 1e-12, 0, 1, 0, 1))
    Inertial(mass=1, inertia=(1e-9, 0, 0, 1e-9, 0, 2e-9 - 1e-27))


def test_inertial_psd_tolerance_is_not_a_free_pass():
    with pytest.raises(IRError):
        Inertial(mass=1, inertia=(1, 0, 0, 1, 0, -1e-3))
    with pytest.raises(IRError):
        Inertial(mass=1, inertia=(1, 1.01, 0, 1, 0, 1))
    with pytest.raises(IRError):
        Inertial(mass=1, inertia=(-1e-3, 0, 0, 1, 0, 1))


def test_inertial_bad_inertia_len_and_nonpositive_definite():
    with pytest.raises(IRError):
        Inertial(mass=1, inertia=(1, 0, 0, 1))
    with pytest.raises(IRError):
        Inertial(mass=1, inertia=(-1, 0, 0, 1, 0, 1))


def test_link_requires_name():
    with pytest.raises(IRError) as e:
        Link("")
    assert "name" in str(e.value)


def test_joint_limit_order():
    with pytest.raises(IRError):
        JointLimit(lower=1.0, upper=0.0)
    with pytest.raises(IRError):
        JointLimit(velocity=-1.0)
    with pytest.raises(IRError):
        JointLimit(effort=-1.0)
    assert JointLimit(lower=-1, upper=1, velocity=10).velocity == 10.0


def test_joint_type_validated():
    with pytest.raises(IRError) as e:
        Joint("j", "wobbly", "a", "b")
    assert "type" in str(e.value)


def test_joint_axis_normalized_and_zero_rejected():
    j = Joint("j", "revolute", "a", "b", axis=(0, 0, 2))
    assert j.axis == (0.0, 0.0, 1.0)
    with pytest.raises(IRError):
        Joint("j", "revolute", "a", "b", axis=(0, 0, 0))


def test_joint_parent_equals_child_rejected():
    with pytest.raises(IRError):
        Joint("j", "fixed", "a", "a")


NAN = float("nan")
INF = float("inf")


def test_drive_modes_match_actuation_toml():
    from asset_converter.ir.model import DRIVE_MODES

    assert DRIVE_MODES == ("velocity", "position", "effort", "passive")


@pytest.mark.parametrize("mode", ["effort", "passive"])
def test_drive_effort_passive_take_no_gains(mode):
    d = Drive(mode=mode)
    assert d.kv_Nms_rad is None and d.kp_Nm_rad is None and d.kd_Nms_rad is None
    for field in ("kv_Nms_rad", "kp_Nm_rad", "kd_Nms_rad"):
        with pytest.raises(IRError) as e:
            Drive(mode=mode, **{field: 1.0})
        assert field in str(e.value)


def test_drive_velocity_requires_positive_kv_and_forbids_kp_kd():
    assert Drive(mode="velocity", kv_Nms_rad=2).kv_Nms_rad == 2.0
    with pytest.raises(IRError) as e:
        Drive(mode="velocity")
    assert "kv_Nms_rad" in str(e.value)
    with pytest.raises(IRError):
        Drive(mode="velocity", kv_Nms_rad=0.0)
    with pytest.raises(IRError):
        Drive(mode="velocity", kv_Nms_rad=-1.0)
    for field in ("kp_Nm_rad", "kd_Nms_rad"):
        with pytest.raises(IRError) as e:
            Drive(mode="velocity", kv_Nms_rad=1.0, **{field: 1.0})
        assert field in str(e.value)


def test_drive_position_requires_kp_positive_kd_nonnegative():
    d = Drive(mode="position", kp_Nm_rad=100, kd_Nms_rad=0)
    assert d.kp_Nm_rad == 100.0 and d.kd_Nms_rad == 0.0
    with pytest.raises(IRError) as e:
        Drive(mode="position", kd_Nms_rad=1.0)
    assert "kp_Nm_rad" in str(e.value)
    with pytest.raises(IRError) as e:
        Drive(mode="position", kp_Nm_rad=1.0)
    assert "kd_Nms_rad" in str(e.value)
    with pytest.raises(IRError):
        Drive(mode="position", kp_Nm_rad=0.0, kd_Nms_rad=1.0)
    with pytest.raises(IRError):
        Drive(mode="position", kp_Nm_rad=1.0, kd_Nms_rad=-0.1)
    with pytest.raises(IRError) as e:
        Drive(mode="position", kp_Nm_rad=1.0, kd_Nms_rad=1.0, kv_Nms_rad=1.0)
    assert "kv_Nms_rad" in str(e.value)


@pytest.mark.parametrize("bad", [None, NAN, INF, -INF, True, "1"])
@pytest.mark.parametrize(
    "kwargs, field",
    [
        ({"mode": "velocity"}, "kv_Nms_rad"),
        ({"mode": "position", "kd_Nms_rad": 1.0}, "kp_Nm_rad"),
        ({"mode": "position", "kp_Nm_rad": 1.0}, "kd_Nms_rad"),
    ],
)
def test_drive_rejects_none_nan_inf_naming_field(bad, kwargs, field):
    with pytest.raises(IRError) as e:
        Drive(**{**kwargs, field: bad})
    assert field in str(e.value)


def test_drive_bad_mode():
    with pytest.raises(IRError):
        Drive(mode="torque")


def test_drive_old_fields_removed():
    with pytest.raises(TypeError):
        Drive(mode="velocity", damping=1.0)
    with pytest.raises(TypeError):
        Drive(mode="velocity", kv_Nms_rad=1.0, max_velocity=1.0)


def test_sensor_types_match_sim_asset():
    from asset_converter.ir.model import SENSOR_TYPES

    assert SENSOR_TYPES == ("camera", "depth_camera", "2d_lidar", "3d_lidar", "imu")


@pytest.mark.parametrize("t", ["camera", "depth_camera", "2d_lidar", "3d_lidar", "imu"])
def test_sensor_common_fields(t):
    s = Sensor("s", t, "base", update_rate_hz=30)
    assert (s.name, s.type, s.link, s.update_rate_hz) == ("s", t, "base", 30.0)
    assert dict(s.extras) == {}


def test_sensor_validation():
    with pytest.raises(IRError) as e:
        Sensor("x", "radar", "base", update_rate_hz=10)
    assert "type" in str(e.value)
    with pytest.raises(IRError) as e:
        Sensor("x", "lidar", "base", update_rate_hz=10)
    assert "type" in str(e.value)
    with pytest.raises(IRError) as e:
        Sensor("x", "imu", "", update_rate_hz=10)
    assert "link" in str(e.value)
    for bad in (None, 0, -1.0, NAN, INF, True):
        with pytest.raises(IRError) as e:
            Sensor("x", "imu", "base", update_rate_hz=bad)
        assert "update_rate_hz" in str(e.value)
    with pytest.raises(TypeError):
        Sensor("x", "imu", "base", update_rate_hz=1, pose=Pose())


def test_sensor_extras_kept_read_only():
    s = Sensor("s", "imu", "base", update_rate_hz=100, extras={"noise": 0.1})
    assert s.extras["noise"] == 0.1
    with pytest.raises(TypeError):
        s.extras["x"] = 1
    with pytest.raises(IRError):
        Sensor("s", "imu", "base", update_rate_hz=100, extras=[1])


def test_robot_valid_and_frozen():
    r = _robot()
    assert r.root == "base"
    with pytest.raises(dataclasses.FrozenInstanceError):
        r.name = "x"


def test_robot_duplicate_link_and_joint_names():
    with pytest.raises(IRError):
        _robot(links=(Link("a"), Link("a")), joints=())
    j = Joint("j", "fixed", "base", "wheel")
    with pytest.raises(IRError):
        _robot(links=(Link("base"), Link("wheel"), Link("w2")),
               joints=(j, Joint("j", "fixed", "base", "w2")))


def test_robot_joint_unknown_link_names_it():
    with pytest.raises(IRError) as e:
        _robot(joints=(Joint("j", "fixed", "base", "ghost"),))
    assert "ghost" in str(e.value)


def test_robot_must_be_tree():
    # two roots
    with pytest.raises(IRError):
        _robot(links=(Link("a"), Link("b")), joints=())
    # two parents
    with pytest.raises(IRError):
        _robot(
            links=(Link("a"), Link("b"), Link("c")),
            joints=(Joint("j1", "fixed", "a", "c"), Joint("j2", "fixed", "b", "c")),
        )


def test_robot_cycle_detected_with_single_root():
    # a is the only root; b <-> c is a detached cycle, every link has <= 1 parent
    with pytest.raises(IRError) as e:
        _robot(
            links=(Link("a"), Link("b"), Link("c")),
            joints=(Joint("j2", "fixed", "b", "c"), Joint("j3", "fixed", "c", "b")),
        )
    assert "cycle" in str(e.value)


def test_robot_drive_must_target_existing_non_fixed_joint():
    r = _robot(drives={"j": Drive(mode="velocity", kv_Nms_rad=1.0)})
    assert r.drives["j"].mode == "velocity"
    with pytest.raises(IRError) as e:
        _robot(drives={"nope": Drive(mode="passive")})
    assert "nope" in str(e.value)
    fixed = (Joint("f", "fixed", "base", "wheel"),)
    with pytest.raises(IRError):
        _robot(joints=fixed, drives={"f": Drive(mode="passive")})


def test_robot_sensor_parent_must_exist():
    with pytest.raises(IRError) as e:
        _robot(sensors=(Sensor("c", "camera", "ghost", update_rate_hz=10),))
    assert "ghost" in str(e.value)


def test_robot_containers_are_immutable():
    r = _robot(drives={"j": Drive(mode="passive")})
    assert isinstance(r.links, tuple) and isinstance(r.joints, tuple)
    with pytest.raises(TypeError):
        r.drives["x"] = Drive(mode="effort")


def test_robot_is_hashable_and_equal_robots_hash_equal():
    r1 = _robot(drives={"j": Drive(mode="velocity", kv_Nms_rad=1.0)},
                sensors=(Sensor("c", "imu", "base", update_rate_hz=10, extras={"a": 1}),))
    r2 = _robot(drives={"j": Drive(mode="velocity", kv_Nms_rad=1.0)},
                sensors=(Sensor("c", "imu", "base", update_rate_hz=10, extras={"a": 1}),))
    assert r1 == r2 and hash(r1) == hash(r2)
    assert len({r1, r2}) == 1


def test_robot_requires_name_and_links():
    with pytest.raises(IRError):
        Robot("", (Link("a"),), ())
    with pytest.raises(IRError):
        Robot("r", (), ())


def test_no_pxr_import():
    import subprocess
    import sys

    code = (
        "import sys; import asset_converter.ir.model, asset_converter.ir.scene;"
        "sys.exit(any(m == 'pxr' or m.startswith('pxr.') for m in sys.modules))"
    )
    assert subprocess.run([sys.executable, "-c", code]).returncode == 0


def test_sensor_spec_is_read_only_and_separate_from_extras():
    s = Sensor("s", "camera", "base", update_rate_hz=30,
               spec={"width_px": 640}, extras={"a": 1})
    assert s.spec["width_px"] == 640 and s.extras["a"] == 1
    with pytest.raises(TypeError):
        s.spec["width_px"] = 1
    assert dict(Sensor("s", "imu", "base", update_rate_hz=1).spec) == {}


def test_sensor_spec_must_be_a_dict():
    with pytest.raises(IRError, match="spec"):
        Sensor("s", "imu", "base", update_rate_hz=1, spec=[1])
