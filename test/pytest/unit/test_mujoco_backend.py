import subprocess
import sys
import xml.etree.ElementTree as ET

import mujoco
import pytest

from asset_converter.backends.mujoco import convert_urdf
from asset_converter.cli import main
from asset_converter.convert import ConvertError


_ROBOT = """<robot name="arm">
  <link name="base">
    <inertial><mass value="2.5"/>
      <inertia ixx="0.5" iyy="0.5" izz="0.5" ixy="0" ixz="0" iyz="0"/>
    </inertial>
  </link>
  <link name="forearm">
    <inertial><mass value="1.25"/>
      <inertia ixx="0.1" iyy="0.1" izz="0.1" ixy="0" ixz="0" iyz="0"/>
    </inertial>
    <collision><geometry><box size="0.1 0.2 0.3"/></geometry></collision>
  </link>
  <link name="marker">
    <inertial><mass value="1"/>
      <inertia ixx="0.01" iyy="0.01" izz="0.01" ixy="0" ixz="0" iyz="0"/>
    </inertial>
    <visual><geometry><sphere radius="0.02"/></geometry></visual>
  </link>
  <joint name="elbow" type="revolute">
    <parent link="base"/><child link="forearm"/><axis xyz="0 1 0"/>
    <limit lower="-1" upper="1" effort="10" velocity="1"/>
  </joint>
  <joint name="mount" type="fixed">
    <parent link="forearm"/><child link="marker"/>
  </joint>
</robot>"""

_ACTUATION = '[[joint]]\njoint = "elbow"\nmode = "effort"\n'
_SENSORS = '[[sensor]]\nname = "imu"\ntype = "imu"\nlink = "marker"\nupdate_rate_hz = 50\n'
_CONTACT = '[[link]]\nlink = "forearm"\nfriction = 0.42\n'


def _args(urdf, out, *extra):
    return ["model", str(urdf), "--target", "mujoco", "-o", str(out), *extra]


def _toml(folder, name, tables):
    path = folder / f"{name}.toml"
    path.write_text('schema_version = "1.0"\n' + tables)
    return str(path)


def _anchor_to_world(robot):
    world = ET.Element("link", name="world")
    robot.insert(0, world)
    anchor = ET.SubElement(robot, "joint", name="anchor", type="fixed")
    ET.SubElement(anchor, "parent", link="world")
    ET.SubElement(anchor, "child", link="base")
    return world


def test_cli_preserves_fixed_links_and_visuals(tmp_path, load_mjcf, count):
    urdf = tmp_path / "arm.urdf"
    urdf.write_text(_ROBOT)
    original = urdf.read_bytes()
    # Control for the pinned MuJoCo importer with URDF compiler defaults.
    default = mujoco.MjModel.from_xml_path(str(urdf))
    assert "marker" not in [default.body(i).name for i in range(default.nbody)]
    assert default.ngeom == 1

    out = tmp_path / "out"
    result = subprocess.run(
        [sys.executable, "-m", "asset_converter", *_args(
            urdf, out, "--actuation", _toml(tmp_path, "actuation", _ACTUATION),
            "--sensors", _toml(tmp_path, "sensors", _SENSORS),
            "--contact", _toml(tmp_path, "contact", _CONTACT),
        )],
        capture_output=True, text=True,
    )
    assert result.returncode == 0, result.stderr
    xml = out / "arm.xml"
    assert urdf.read_bytes() == original
    assert ET.parse(xml).getroot().tag == "mujoco"
    model = load_mjcf(xml)
    assert [model.body(i).name for i in range(model.nbody)] == [
        "world", "base", "forearm", "marker",
    ]
    assert count(model, "joint") == 2
    assert model.joint("elbow").type[0] == mujoco.mjtJoint.mjJNT_HINGE
    assert model.ngeom == 2
    marker = model.body("marker")
    assert marker.geomnum[0] == 1
    assert model.geom_type[marker.geomadr[0]] == mujoco.mjtGeom.mjGEOM_SPHERE
    assert count(model, "actuator") == 1
    assert model.actuator_trnid[0, 0] == model.joint("elbow").id
    assert count(model, "sensor") == 2
    site = model.site("imu")
    assert model.site_bodyid[site.id] == marker.id
    for kind in ("accelerometer", "gyro"):
        assert model.sensor_objid[model.sensor(f"imu_{kind}").id] == site.id
    collision = model.body("forearm").geomadr[0]
    assert model.geom_friction[collision] == pytest.approx((0.42, 0.005, 0.0001))


@pytest.mark.parametrize("friction", [0.9, 0.0, None],
                         ids=["listed", "zero", "no-contact-file"])
def test_friction_is_explicit_on_each_collision_geom(tmp_path, load_mjcf, friction):
    urdf = tmp_path / "arm.urdf"
    robot = ET.fromstring("""<robot name="arm">
      <link name="base">
        <collision name="foot"><geometry><box size="1 1 1"/></geometry></collision>
      </link>
      <link name="forearm">
        <collision name="pad"><geometry><box size="0.1 0.2 0.3"/></geometry></collision>
        <collision name="tip"><geometry><sphere radius="0.1"/></geometry></collision>
        <visual name="cover"><geometry><cylinder radius="0.2" length="1"/></geometry></visual>
      </link>
      <joint name="mount" type="fixed"><parent link="base"/><child link="forearm"/></joint>
    </robot>""")
    _anchor_to_world(robot)
    ET.ElementTree(robot).write(urdf)
    out = tmp_path / "out"
    args = _args(urdf, out)
    if friction is not None:
        tables = f'[[link]]\nlink = "forearm"\nfriction = {friction}\n'
        args.extend(["--contact", _toml(tmp_path, "contact", tables)])
    assert main(args) == 0

    xml = out / "arm.xml"
    model = load_mjcf(xml)
    geoms = {g.get("name"): g for g in ET.parse(xml).findall(".//worldbody//geom")}
    forearm_mu = 1.0 if friction is None else friction
    for name, mu in [("foot", 1.0), ("pad", forearm_mu), ("tip", forearm_mu)]:
        expected = pytest.approx((mu, 0.005, 0.0001))
        assert model.geom_friction[model.geom(name).id] == expected
        # A compiled model alone cannot distinguish an omitted default.
        assert tuple(map(float, geoms[name].attrib["friction"].split())) == expected
    assert "friction" not in geoms["cover"].attrib


@pytest.mark.parametrize("anchored", [False, True], ids=["floating", "fixed"])
def test_world_link_selects_base_joint_and_preserves_mass(tmp_path, load_mjcf, anchored):
    robot = ET.fromstring(_ROBOT)
    if anchored:
        _anchor_to_world(robot)
    # Source compiler options must not inflate the URDF masses or moments.
    ET.SubElement(ET.SubElement(robot, "mujoco"), "compiler",
                  boundmass="4", boundinertia="1")
    urdf = tmp_path / "arm.urdf"
    ET.ElementTree(robot).write(urdf)
    out = tmp_path / "out"
    assert main(_args(urdf, out)) == 0
    model = load_mjcf(out / "arm.xml")

    base = model.body("base").id
    free_bodies = [model.jnt_bodyid[j] for j in range(model.njnt)
                   if model.jnt_type[j] == mujoco.mjtJoint.mjJNT_FREE]
    assert free_bodies == ([] if anchored else [base])
    assert model.njnt == (1 if anchored else 2)
    assert model.joint("elbow").type[0] == mujoco.mjtJoint.mjJNT_HINGE
    assert model.body_weldid[base] == (0 if anchored else base)
    expected_mass = sum(float(mass.attrib["value"])
                        for mass in robot.findall("link/inertial/mass"))
    assert model.body_mass.sum() == pytest.approx(expected_mass, rel=0, abs=1e-9)
    assert model.body("forearm").inertia == pytest.approx([0.1, 0.1, 0.1])


@pytest.mark.parametrize(("ixx", "effort"), [(0.075, 10), (0.1, 17.25)],
                         ids=["edited-inertia", "edited-effort"])
def test_mjcf_tracks_urdf_inertia_and_effort(tmp_path, load_mjcf, ixx, effort):
    robot = ET.fromstring(_ROBOT)
    robot.find("link[@name='forearm']/inertial/inertia").set("ixx", str(ixx))
    robot.find("joint[@name='elbow']/limit").set("effort", str(effort))
    urdf = tmp_path / "arm.urdf"
    ET.ElementTree(robot).write(urdf)
    actuation = _toml(tmp_path, "actuation", _ACTUATION)

    model = load_mjcf(convert_urdf(urdf, tmp_path / "out", actuation=actuation))
    # MuJoCo stores principal moments. The two other diagonal entries are both 0.1.
    assert sorted(model.body("forearm").inertia) == pytest.approx((ixx, 0.1, 0.1))
    motor = model.actuator("elbow").id
    assert model.actuator_forcelimited[motor]
    assert model.actuator_forcerange[motor] == pytest.approx((-effort, effort))


@pytest.mark.parametrize("name", ["base", "forearm", "marker"])
def test_moving_link_requires_inertial_before_import(tmp_path, monkeypatch, name):
    robot = ET.fromstring(_ROBOT)
    if name != "base":
        _anchor_to_world(robot)
    link = robot.find(f"link[@name='{name}']")
    link.remove(link.find("inertial"))
    urdf = tmp_path / "arm.urdf"
    ET.ElementTree(robot).write(urdf)

    def unexpected_import(*args, **kwargs):
        pytest.fail("Missing inertial must be reported before URDF import")

    monkeypatch.setattr(mujoco.MjSpec, "from_string", staticmethod(unexpected_import))
    with pytest.raises(ConvertError, match=f"moving link '{name}' is missing <inertial>"):
        convert_urdf(urdf, tmp_path / "out")


def test_world_welded_links_can_omit_inertial(tmp_path, load_mjcf):
    robot = ET.fromstring(_ROBOT)
    _anchor_to_world(robot)
    base = robot.find("link[@name='base']")
    base.remove(base.find("inertial"))
    # Reattach the marker to the fixed base to give it a two-joint path to world.
    robot.find("joint[@name='mount']/parent").set("link", "base")
    marker = robot.find("link[@name='marker']")
    marker.remove(marker.find("inertial"))
    urdf = tmp_path / "arm.urdf"
    ET.ElementTree(robot).write(urdf)

    model = load_mjcf(convert_urdf(urdf, tmp_path / "out"))
    for name in ("base", "marker"):
        assert model.body_mass[model.body(name).id] == 0


@pytest.mark.parametrize("element", ["inertial", "visual", "collision"])
def test_mujoco_rejects_nonempty_world_link(tmp_path, capsys, element):
    robot = ET.fromstring(_ROBOT)
    _anchor_to_world(robot).append(robot.find(f"link/{element}"))
    urdf = tmp_path / "arm.urdf"
    ET.ElementTree(robot).write(urdf)
    out = tmp_path / "out"
    assert main(_args(urdf, out)) == 1
    error = capsys.readouterr().err
    assert f"'world' link must be empty, found: {element}" in error
    assert not out.exists()


@pytest.mark.parametrize("request_balance", [False, True], ids=["default", "balance-requested"])
def test_mujoco_rejects_inertia_triangle_violation(tmp_path, capsys, request_balance):
    robot = ET.fromstring(_ROBOT)
    robot.find("link[@name='forearm']/inertial/inertia").set("izz", "0.3")
    if request_balance:
        ET.SubElement(ET.SubElement(robot, "mujoco"), "compiler", balanceinertia="true")
    urdf = tmp_path / "arm.urdf"
    ET.ElementTree(robot).write(urdf)
    out = tmp_path / "out"
    assert main(_args(urdf, out)) == 1
    assert "inertia" in capsys.readouterr().err.lower()
    assert not out.exists()


def test_backend_imports_without_pxr():
    result = subprocess.run(
        [sys.executable, "-c",
         "import sys\nsys.modules['pxr'] = None\n"
         "from asset_converter.backends.mujoco import convert_urdf, model, scene\n"
         "from asset_converter.backends.gazebo import scene as gazebo_scene\n"
         "assert all(map(callable, (convert_urdf, model.write_model, scene.emit_scene, "
         "gazebo_scene.emit_scene)))"],
        capture_output=True, text=True,
    )
    assert result.returncode == 0, result.stderr


def _package_mesh(tmp_path, obj):
    package = tmp_path / "description"
    meshes = package / "meshes"
    meshes.mkdir(parents=True)
    (meshes / "tetra.obj").write_text(obj)
    urdf = tmp_path / "arm.urdf"
    urdf.write_text(_ROBOT.replace(
        '<sphere radius="0.02"/>',
        '<mesh filename="package://parts/meshes/tetra.obj"/>',
    ))
    return urdf, package


def test_package_mesh_loads_from_relocated_output(tmp_path, load_mjcf, monkeypatch):
    urdf, package = _package_mesh(tmp_path, (
        "v 0 0 0\nv 1 0 0\nv 0 1 0\nv 0 0 1\n"
        "f 1 3 2\nf 1 2 4\nf 2 3 4\nf 3 1 4\n"
    ))
    # Inspect the actual URDF handed to MuJoCo while the source is still on disk.
    original = urdf.read_bytes()
    from_string = mujoco.MjSpec.from_string
    compilers = []

    def read_spec(xml, *args, **kwargs):
        assert urdf.read_bytes() == original
        compilers.append(ET.fromstring(xml).find("mujoco/compiler"))
        return from_string(xml, *args, **kwargs)

    monkeypatch.setattr(mujoco.MjSpec, "from_string", staticmethod(read_spec))
    out = tmp_path / "out"
    out.mkdir()
    (out / "keep.txt").write_text("keep")
    assert main(_args(urdf, out, "--package", f"parts={package}")) == 0
    assert any(c is not None and c.get("meshdir") and
               c.get("discardvisual") == c.get("fusestatic") == "false"
               for c in compilers)
    assert urdf.read_bytes() == original
    package.rename(tmp_path / "unavailable")
    relocated = out.rename(tmp_path / "relocated")
    assert (relocated / "keep.txt").read_text() == "keep"
    model = load_mjcf(relocated / "arm.xml")
    assert model.nmesh == 1
    assert model.geom_type[model.body("marker").geomadr[0]] == mujoco.mjtGeom.mjGEOM_MESH


@pytest.mark.parametrize(("name", "tables", "problem"), [
    ("actuation", _ACTUATION.replace("elbow", "absent_joint"), "absent_joint"),
    ("sensors", _SENSORS.replace("marker", "absent_link"), "absent_link"),
    ("contact", _CONTACT.replace("0.42", "-1"), "friction"),
    pytest.param("contact", _CONTACT.replace("forearm", "marker"), "marker",
                 id="contact-visual-only-link"),
])
def test_invalid_config_exits_1_before_output(tmp_path, capsys, name, tables, problem):
    urdf = tmp_path / "arm.urdf"
    urdf.write_text(_ROBOT)
    out = tmp_path / "out"
    path = _toml(tmp_path, name, tables)
    assert main(_args(urdf, out, f"--{name}", path)) == 1
    err = capsys.readouterr().err
    assert path in err and problem in err
    assert "Traceback" not in err
    assert not out.exists()


def test_preflight_reports_unexpanded_xacro(tmp_path, capsys):
    urdf = tmp_path / "arm.urdf"
    urdf.write_text(_ROBOT.replace('name="arm"', 'name="${robot}"'))
    out = tmp_path / "out"
    assert main(_args(urdf, out)) == 1
    err = capsys.readouterr().err
    assert "unexpanded xacro" in err and "${robot}" in err
    assert not out.exists()


@pytest.mark.parametrize("existing", [False, True], ids=["new", "existing"])
def test_invalid_mesh_leaves_output_untouched(tmp_path, capsys, existing):
    # The mesh passes shared preflight (present OBJ) but fails in MuJoCo.
    urdf, package = _package_mesh(tmp_path, "v 0 0 0\n")
    out = tmp_path / "out"
    if existing:
        out.mkdir()
        (out / "arm.xml").write_text("old model")
        (out / "keep.txt").write_text("keep")

    def snapshot():
        return {p.relative_to(tmp_path): p.read_bytes() if p.is_file() else None
                for p in tmp_path.rglob("*")}

    before = snapshot()
    assert main(_args(urdf, out, "--package", f"parts={package}")) == 1
    err = capsys.readouterr().err
    assert err.strip() and "Traceback" not in err
    assert snapshot() == before


def test_bad_package_argument_exits_2(tmp_path, capsys):
    out = tmp_path / "out"
    assert main(_args(tmp_path / "arm.urdf", out, "--package", "parts")) == 2
    assert "--package expects NAME=PATH" in capsys.readouterr().err
    assert not out.exists()
