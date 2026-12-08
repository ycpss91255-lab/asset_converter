import xml.etree.ElementTree as ET

import pytest

from asset_converter.backends import mujoco


@pytest.mark.parametrize("effort", [12.0, None, 0.0], ids=["limited", "missing", "zero"])
def test_force_range_attrs(effort):
    attrs = mujoco.force_range_attrs(effort)
    if effort == 12.0:
        assert attrs["forcelimited"] == "true"
        assert tuple(map(float, attrs["forcerange"].split())) == (-12, 12)
    else:
        assert attrs["forcelimited"] == "false"


@pytest.mark.parametrize(("mode", "gains"), [
    ("position", "kp_Nm_rad = 7.5\nkd_Nms_rad = 0.0"),
    ("velocity", "kv_Nms_rad = 2.25"),
], ids=["position", "velocity"])
@pytest.mark.parametrize("effort", [12, None, 0], ids=["limited", "missing", "zero"])
def test_urdf_effort_limits_only_the_driven_joint(tmp_path, load_mjcf, mode, gains, effort):
    urdf = tmp_path / "arm.urdf"
    effort_attr = "" if effort is None else f' effort="{effort}"'
    urdf.write_text(f"""<robot name="arm">
      <link name="base">
        <inertial><mass value="1"/>
          <origin xyz="0 0 0" rpy="0 0 0"/>
          <inertia ixx="0.01" ixy="0" ixz="0" iyy="0.01" iyz="0" izz="0.01"/>
        </inertial>
      </link>
      <link name="arm">
        <inertial><mass value="1"/>
          <inertia ixx="0.01" ixy="0" ixz="0" iyy="0.01" iyz="0" izz="0.01"/>
        </inertial>
      </link>
      <link name="hand">
        <inertial><mass value="0.5"/>
          <inertia ixx="0.005" ixy="0" ixz="0" iyy="0.005" iyz="0" izz="0.005"/>
        </inertial>
      </link>
      <joint name="elbow" type="revolute">
        <parent link="base"/><child link="arm"/><axis xyz="0 1 0"/>
        <limit lower="-1" upper="1" velocity="2"{effort_attr}/>
      </joint>
      <joint name="wrist" type="revolute">
        <parent link="arm"/><child link="hand"/><axis xyz="0 0 1"/>
        <limit lower="-1" upper="1" velocity="1" effort="30"/>
      </joint>
    </robot>""")
    actuation = tmp_path / "actuation.toml"
    actuation.write_text(
        'schema_version = "1.0"\n'
        '[[joint]]\njoint = "wrist"\nmode = "passive"\n'
        f'[[joint]]\njoint = "elbow"\nmode = "{mode}"\n{gains}\n'
    )

    path = mujoco.convert_urdf(urdf, tmp_path / "out", actuation=actuation)
    model = load_mjcf(path)
    assert model.nu == 1
    assert model.actuator_trnid[0, 0] == model.joint("elbow").id
    actuator = ET.parse(path).find("./actuator/*[@joint='elbow']")
    assert actuator is not None
    if effort == 12:
        assert model.actuator_forcerange[0] == pytest.approx((-12, 12))
        assert model.actuator_forcelimited[0] == 1
        assert actuator.get("forcelimited") == "true"
        assert tuple(map(float, actuator.attrib["forcerange"].split())) == (-12, 12)
    else:
        assert model.actuator_forcelimited[0] == 0
        assert actuator.get("forcelimited") == "false"
