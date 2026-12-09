import struct
import xml.etree.ElementTree as ET
from pathlib import Path

import mujoco
import pytest

from asset_converter.cli import main
from asset_converter.preflight import PreflightError, check_urdf


_VERTICES = ((0, 0, 0), (1, 0, 0), (0, 1, 0), (0, 0, 1))
_FACES = ((0, 2, 1), (0, 1, 3), (1, 2, 3), (2, 0, 3))


def _binary_stl():
    # Binary STL stores each triangle as a normal, three vertices and an attribute.
    data = bytearray(struct.pack("<80sI", b"tetrahedron", len(_FACES)))
    for face in _FACES:
        data.extend(struct.pack("<3f", 0, 0, 0))
        for index in face:
            data.extend(struct.pack("<3f", *_VERTICES[index]))
        data.extend(struct.pack("<H", 0))
    return bytes(data)


def _binary_msh():
    # MuJoCo MSH header counts vertices, normals, UVs and triangular faces.
    return (struct.pack("<4i", len(_VERTICES), 0, 0, len(_FACES))
            + b"".join(struct.pack("<3f", *v) for v in _VERTICES)
            + b"".join(struct.pack("<3i", *f) for f in _FACES))


def _robot(tmp_path, *package_paths):
    urdf = tmp_path / "robot.urdf"
    visuals = "".join(
        f'<visual><geometry><mesh filename="package://parts/{path}"/></geometry></visual>'
        for path in package_paths
    )
    urdf.write_text(f"""<robot name="robot"><link name="base">
        <inertial><mass value="1"/>
          <inertia ixx="0.01" iyy="0.01" izz="0.01" ixy="0" ixz="0" iyz="0"/>
        </inertial>
        {visuals}
    </link></robot>""")
    return urdf


def _convert(urdf, package, out):
    return main(["model", str(urdf), "--target", "mujoco",
                 "--package", f"parts={package}", "-o", str(out)])


def test_mujoco_msh_unit_check_uses_scaled_bounds(tmp_path):
    (tmp_path / "hub.msh").write_bytes(_binary_msh())
    urdf = _robot(tmp_path, "hub.msh")
    packages = {"parts": tmp_path}
    robot = check_urdf(urdf, packages, target="mujoco")
    robot.find(".//mesh").set("scale", "1000 1000 1000")
    ET.ElementTree(robot).write(urdf)
    with pytest.raises(PreflightError, match="hub[.]msh"):
        check_urdf(urdf, packages, target="mujoco")


def test_package_meshes_survive_relocation_and_basename_collisions(tmp_path, load_mjcf):
    obj = b"v 0 0 0\nv 1 0 0\nv 0 1 0\nv 0 0 1\nf 1 3 2\nf 1 2 4\nf 2 3 4\nf 3 1 4\n"
    sources = {
        "left/cover.obj": obj,
        "right/cover.obj": obj.replace(b"v 1 0 0", b"v 2 0 0"),
        "mount.stl": _binary_stl(),
        "hub.msh": _binary_msh(),
    }
    package = tmp_path / "description"
    for name, contents in sources.items():
        path = package / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(contents)
    urdf = _robot(tmp_path, *sources, "left/cover.obj")
    out = tmp_path / "out"
    assert _convert(urdf, package, out) == 0

    package.rename(tmp_path / "unavailable")
    relocated = out.rename(tmp_path / "relocated")
    xml = relocated / "robot.xml"
    root = ET.parse(xml).getroot()
    meshdir = Path(root.find("compiler").attrib["meshdir"])
    assert not meshdir.is_absolute()
    contents = []
    for mesh in root.findall("asset/mesh"):
        filename = Path(mesh.attrib["file"])
        assert not filename.is_absolute()
        path = (relocated / meshdir / filename).resolve()
        assert path.is_relative_to(relocated)
        contents.append(path.read_bytes())
    assert sorted(contents) == sorted(sources.values())

    model = load_mjcf(xml)
    assert model.nmesh == len(sources)
    assert model.ngeom == len(sources) + 1
    assert set(model.geom_dataid) == set(range(model.nmesh))


@pytest.mark.parametrize("other_problems", [False, True], ids=["dae-only", "mixed"])
def test_unsupported_meshes_report_original_filenames_before_import(
    tmp_path, capsys, monkeypatch, other_problems,
):
    package = tmp_path / "description"
    package.mkdir()
    names = ["cover.dae"]
    (package / "cover.dae").write_text("<COLLADA/>")
    if other_problems:
        names.extend(["frame.DAE", "wheel.fbx", "missing.stl"])
        (package / "frame.DAE").write_text("<COLLADA/>")
        (package / "wheel.fbx").touch()
    urdf = _robot(tmp_path, *names)
    out = tmp_path / "out"

    def unexpected_import(*args, **kwargs):
        pytest.fail("Unsupported mesh formats must be reported before URDF import")

    monkeypatch.setattr(mujoco.MjSpec, "from_string", staticmethod(unexpected_import))
    assert _convert(urdf, package, out) == 1
    err = capsys.readouterr().err
    for name in names:
        assert name in err
    assert not out.exists()
