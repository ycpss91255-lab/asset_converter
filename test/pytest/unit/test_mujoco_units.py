import xml.etree.ElementTree as ET

import pytest

from asset_converter.backends.mujoco import convert_urdf


@pytest.fixture
def hinge_urdf(tmp_path):
    path = tmp_path / "arm.urdf"
    path.write_text("""
        <robot name="arm">
          <mujoco><compiler angle="degree"/></mujoco>
          <link name="base">
            <inertial>
              <mass value="1"/>
              <inertia ixx="0.1" iyy="0.1" izz="0.1" ixy="0" ixz="0" iyz="0"/>
            </inertial>
          </link>
          <link name="arm">
            <inertial>
              <mass value="1.234567891"/>
              <inertia ixx="0.02" iyy="0.02" izz="0.02" ixy="0" ixz="0" iyz="0"/>
            </inertial>
            <collision><geometry><box size="0.1 0.2 0.3"/></geometry></collision>
          </link>
          <joint name="elbow" type="revolute">
            <parent link="base"/><child link="arm"/><axis xyz="0 1 0"/>
            <limit lower="-1.57079632679" upper="0.78539816339" effort="10" velocity="2"/>
          </joint>
        </robot>
    """)
    return path


def test_hinge_range_stays_in_radians_in_xml_and_compiled_model(hinge_urdf, tmp_path, load_mjcf):
    limit = ET.parse(hinge_urdf).find("./joint[@name='elbow']/limit")
    expected = tuple(float(limit.attrib[key]) for key in ("lower", "upper"))

    path = convert_urdf(hinge_urdf, tmp_path / "out")
    xml = ET.parse(path)
    compiler = xml.find("./compiler")
    assert compiler is not None
    assert compiler.attrib["angle"] == "radian"
    assert compiler.attrib["meshdir"] == "meshes"
    assert compiler.attrib["inertiafromgeom"] == "false"
    hinge = xml.find("./worldbody//joint[@name='elbow']")
    assert hinge is not None
    assert tuple(map(float, hinge.attrib["range"].split())) == pytest.approx(expected)

    model = load_mjcf(path)
    assert model.body("arm").mass[0] == 1.234567891
    elbow = model.joint("elbow").id
    assert model.jnt_limited[elbow]
    assert model.jnt_range[elbow] == pytest.approx(expected)


@pytest.mark.parametrize(("mode", "gains", "expected_gain", "expected_kv"), [
    ("position", "kp_Nm_rad = 7.5\nkd_Nms_rad = 1.25", 7.5, 1.25),
    ("velocity", "kv_Nms_rad = 2.25", 2.25, 2.25),
])
def test_compiled_drive_keeps_per_radian_gain(
    hinge_urdf, tmp_path, load_mjcf, mode, gains, expected_gain, expected_kv,
):
    actuation = tmp_path / "actuation.toml"
    actuation.write_text(
        'schema_version = "1.0"\n[[joint]]\njoint = "elbow"\n'
        f'mode = "{mode}"\n{gains}\n'
    )
    path = convert_urdf(hinge_urdf, tmp_path / "out", actuation=actuation)
    model = load_mjcf(path)
    elbow = model.joint("elbow").id
    # Both servos take their control input in SI (rad or rad/s).
    assert model.nu == 1
    assert model.actuator_trnid[0, 0] == elbow
    assert model.actuator_gainprm[0, 0] == pytest.approx(expected_gain)
    # A servo's velocity feedback contributes -kv * joint_velocity.
    assert model.actuator_biasprm[0, 2] == pytest.approx(-expected_kv)


@pytest.mark.parametrize("mode", ["effort", "passive"])
def test_drive_mode_emits_no_actuator(hinge_urdf, tmp_path, load_mjcf, mode):
    actuation = tmp_path / "actuation.toml"
    actuation.write_text(
        'schema_version = "1.0"\n[[joint]]\njoint = "elbow"\n'
        f'mode = "{mode}"\n'
    )
    path = convert_urdf(hinge_urdf, tmp_path / "out", actuation=actuation)
    assert ET.parse(path).find("./actuator/*") is None
    assert load_mjcf(path).nu == 0
