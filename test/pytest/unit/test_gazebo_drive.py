import xml.etree.ElementTree as ET

import pytest

from asset_converter.convert import ConvertError, convert_model


POSITION = ("gz-sim-joint-position-controller-system", "gz::sim::systems::JointPositionController")
VELOCITY = ("gz-sim-joint-controller-system", "gz::sim::systems::JointController")
EFFORT = ("gz-sim-apply-joint-force-system", "gz::sim::systems::ApplyJointForce")


@pytest.mark.parametrize(("joint_xml", "joint"), [
    pytest.param('<joint name="mount" type="fixed"/>', "mount", id="fixed"),
    pytest.param('<joint name="elbow" type="revolute"/>', "absent", id="unknown"),
    pytest.param('<frame name="mount" attached_to="base"/>', "mount", id="reduced-to-frame"),
])
def test_add_joint_plugin_rejects_undrivable_joint(joint_xml, joint):
    from asset_converter.backends.gazebo.drive import add_joint_plugin

    model = ET.fromstring(f'<model name="arm"><link name="base"/>{joint_xml}</model>')
    with pytest.raises(ValueError, match=joint):
        add_joint_plugin(model, *POSITION, joint, {})
    assert model.find("plugin") is None


def test_add_joint_plugin_rejects_second_controller_for_same_joint():
    from asset_converter.backends.gazebo.drive import add_joint_plugin

    model = ET.fromstring("""
        <model name="arm">
          <joint name="elbow" type="revolute"/>
          <joint name="wrist" type="revolute"/>
          <plugin filename="gz-sim-joint-state-publisher-system"
                  name="gz::sim::systems::JointStatePublisher"><joint_name>elbow</joint_name></plugin>
        </model>
    """)
    add_joint_plugin(model, *VELOCITY, "elbow", {})
    add_joint_plugin(model, *VELOCITY, "wrist", {})
    before = ET.tostring(model)
    with pytest.raises(ValueError, match="elbow"):
        add_joint_plugin(model, *POSITION, "elbow", {})
    assert ET.tostring(model) == before
    controllers = model.findall(f"plugin[@name='{VELOCITY[1]}']")
    assert sorted(plugin.findtext("joint_name") for plugin in controllers) == ["elbow", "wrist"]


@pytest.mark.parametrize("effort", [None, "inf", "0"], ids=["unspecified", "sdformat-default", "zero"])
def test_controller_distinguishes_unbounded_effort_from_zero(effort):
    from asset_converter.backends.gazebo.drive import add_joint_plugin

    model = ET.fromstring("""
        <model name="arm"><joint name="wheel" type="revolute"><axis><limit/></axis></joint></model>
    """)
    if effort is not None:
        ET.SubElement(model.find("joint/axis/limit"), "effort").text = effort
    add_joint_plugin(model, *POSITION, "wheel", {"p_gain": 8.75, "d_gain": 0.375})
    plugin, = model.findall("plugin")
    assert float(plugin.findtext("p_gain")) == 8.75
    assert float(plugin.findtext("d_gain")) == 0.375
    if effort == "0":
        assert float(plugin.findtext("cmd_min")) == float(plugin.findtext("cmd_max")) == 0
    else:
        assert plugin.find("cmd_min") is None and plugin.find("cmd_max") is None


@pytest.mark.parametrize("effort", ["invalid", "-1", "NaN"])
@pytest.mark.parametrize("controller", [POSITION, VELOCITY], ids=["position", "velocity"])
def test_add_joint_plugin_rejects_invalid_effort(controller, effort):
    from asset_converter.backends.gazebo.drive import add_joint_plugin

    model = ET.fromstring(f"""
        <model name="arm"><joint name="wheel" type="revolute">
          <axis><limit><effort>{effort}</effort></limit></axis>
        </joint></model>
    """)
    with pytest.raises(ConvertError):
        add_joint_plugin(model, *controller, "wheel", {})
    assert model.find("plugin") is None


@pytest.mark.parametrize(("mode", "system", "gains"), [
    pytest.param("position", POSITION, "kp_Nm_rad = 13.25\nkd_Nms_rad = 0.625", id="position"),
    pytest.param("velocity", VELOCITY, "kv_Nms_rad = 2.75", id="velocity"),
    pytest.param("effort", EFFORT, "", id="effort"),
])
def test_actuation_writes_model_plugin_for_urdf_joint(gazebo_model, tmp_path, mode, system, gains):
    tree = ET.parse(gazebo_model)
    joint = tree.find("joint[@name='elbow']")
    joint.set("name", "arm-elbow")
    joint.find("limit").set("effort", "7.125")
    # A second movable joint without a TOML entry must stay passive.
    mount = tree.find("joint[@name='mount_joint']")
    mount.set("type", "continuous")
    ET.SubElement(mount, "axis", xyz="1 0 0")
    tree.getroot().remove(tree.find("gazebo[@reference='mount_joint']"))
    tree.write(gazebo_model)
    actuation = tmp_path / "actuation.toml"
    actuation.write_text(
        f'schema_version = "1.0"\n[[joint]]\njoint = "arm-elbow"\nmode = "{mode}"\n{gains}\n'
    )

    product = convert_model("gazebo", gazebo_model, tmp_path / "out", actuation=actuation)
    model = ET.parse(product).find("model")
    plugin, = model.findall("plugin")
    assert list(model.iter("plugin")) == [plugin]
    assert (plugin.get("filename"), plugin.get("name")) == system
    assert [node.text for node in plugin.findall("joint_name")] == ["arm-elbow"]
    assert model.find("joint[@name='arm-elbow']") is not None
    if mode == "effort":
        assert plugin.find("cmd_min") is None and plugin.find("cmd_max") is None
    else:
        assert float(plugin.findtext("cmd_min")) == -7.125
        assert float(plugin.findtext("cmd_max")) == 7.125
    if mode == "position":
        assert float(plugin.findtext("p_gain")) == 13.25
        assert float(plugin.findtext("d_gain")) == 0.625
    elif mode == "velocity":
        assert float(plugin.findtext("p_gain")) == 2.75
        assert plugin.findtext("use_force_commands") in {"true", "1"}


def _drive_with_extras(tmp_path, mode):
    actuation = tmp_path / "actuation.toml"
    gains = "kv_Nms_rad = 2.75\n" if mode == "velocity" else ""
    actuation.write_text(
        f'schema_version = "1.0"\n[[joint]]\njoint = "elbow"\nmode = "{mode}"\n'
        f'{gains}[joint.extras]\nvelocity_tau_s = 0.125\narmature_kgm2 = 0.03125\n'
    )
    return actuation


@pytest.mark.parametrize("mode", ["velocity", "passive"])
def test_unsupported_drive_extras_reported_and_omitted(gazebo_model, tmp_path, mode, capsys):
    actuation = _drive_with_extras(tmp_path, mode)
    product = convert_model("gazebo", gazebo_model, tmp_path / "out", actuation=actuation)

    stderr = capsys.readouterr().err.splitlines()
    losses = [line for line in stderr if line.startswith("conversion-loss:")]
    assert losses == [
        f"conversion-loss: target=gazebo status=unsupported field=joint/elbow.extras.{field} "
        f"value={value} reason=no-official-sdf-element"
        for field, value in [("armature_kgm2", 0.03125), ("velocity_tau_s", 0.125)]
    ]
    unsupported = {"armature", "armature_kgm2", "velocity_tau_s"}
    root = ET.parse(product).getroot()
    if mode == "passive":
        assert root.find(".//plugin") is None
    for node in root.iter():
        assert node.tag not in unsupported
        assert unsupported.isdisjoint(node.attrib)
    dynamics = root.find("model/joint[@name='elbow']/axis/dynamics")
    assert float(dynamics.findtext("damping")) == 0.3
    assert float(dynamics.findtext("friction")) == 0.07


def test_strict_drive_losses_abort_publication(gazebo_model, tmp_path):
    out = tmp_path / "out"
    actuation = _drive_with_extras(tmp_path, "velocity")
    with pytest.raises(ConvertError, match=r"strict conversion failed \(reported losses: 2\)"):
        convert_model("gazebo", gazebo_model, out, actuation=actuation, strict=True)
    assert not out.exists()
