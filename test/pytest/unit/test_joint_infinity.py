import re
import xml.etree.ElementTree as ET
from functools import partial

import pytest

from asset_converter.backends import mujoco
from asset_converter.convert import ConvertError, convert_model


@pytest.mark.parametrize("convert", [
    pytest.param(mujoco.convert_urdf, id="mujoco"),
    pytest.param(partial(convert_model, "isaac"), id="isaac"),
    pytest.param(partial(convert_model, "gazebo"), id="gazebo"),
])
@pytest.mark.parametrize("field", ["effort", "velocity", "armature_kgm2", "damping", "friction"])
@pytest.mark.parametrize("raw", ["inf", "-inf"], ids=["positive", "negative"])
def test_rejects_infinite_joint_value(gazebo_model, tmp_path, convert, field, raw):
    actuation = tmp_path / "actuation.toml"
    config = (
        'schema_version = "1.0"\n'
        '[[joint]]\njoint = "elbow"\nmode = "velocity"\nkv_Nms_rad = 1\n'
    )
    if field == "armature_kgm2":
        config += f"[joint.extras]\narmature_kgm2 = {raw}\n"
    else:
        tree = ET.parse(gazebo_model)
        element = tree.find(f"joint[@name='elbow']/*[@{field}]")
        element.set(field, raw)
        tree.write(gazebo_model)
    actuation.write_text(config)

    with pytest.raises(ConvertError) as exc:
        convert(gazebo_model, tmp_path / "out", actuation=actuation)

    message = str(exc.value)
    assert re.search(r"\belbow\b", message), message
    assert re.search(rf"(?<![\w+-]){re.escape(raw)}\b", message), message
