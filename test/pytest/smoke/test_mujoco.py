import pytest


def test_mujoco_compiles_minimal_mjcf_string():
    import mujoco

    model = mujoco.MjModel.from_xml_string("""
        <mujoco>
          <worldbody>
            <body>
              <freejoint/>
              <geom type="sphere" size="0.1"/>
            </body>
          </worldbody>
        </mujoco>
    """)
    assert model.nbody == 2  # world and sphere
    assert model.njnt == 1


@pytest.mark.parametrize(("camera", "devices", "expected"), [
    ("", '<actuator><motor joint="hinge"/></actuator>', (1, 1, 0, 0)),
    ("", '<sensor><jointpos joint="hinge"/><jointvel joint="hinge"/></sensor>', (1, 0, 2, 0)),
    ("<camera/>", "", (1, 0, 0, 1)),
], ids=["actuator", "sensors", "camera"])
def test_load_mjcf_counts_compiled_objects(tmp_path, load_mjcf, count, camera, devices, expected):
    import mujoco

    path = tmp_path / "model.xml"
    path.write_text(f"""
        <mujoco>
          <worldbody>
            {camera}
            <body>
              <joint name="hinge"/>
              <geom type="sphere" size="0.1"/>
            </body>
          </worldbody>
          {devices}
        </mujoco>
    """)
    model = load_mjcf(path)
    assert isinstance(model, mujoco.MjModel)
    kinds = ("joint", "actuator", "sensor", "camera")
    assert tuple(count(model, kind) for kind in kinds) == expected


def test_load_mjcf_rejects_unknown_element(tmp_path, load_mjcf):
    path = tmp_path / "invalid.xml"
    path.write_text("<mujoco><worldbody><unknown_element/></worldbody></mujoco>")
    with pytest.raises(ValueError, match="unknown_element"):
        load_mjcf(path)
