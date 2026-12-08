import pytest

from asset_converter.preflight import PreflightError, check_urdf

OBJ = "o t\nv 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 3\n"
STL = "solid t\nendsolid t\n"
INERTIAL = (
    '<inertial><mass value="{mass}"/>'
    '<inertia ixx="1" ixy="0" ixz="0" iyy="1" iyz="0" izz="1"/></inertial>'
)


def _urdf(tmp_path, *filenames, name="r.urdf"):
    links = "".join(
        f'<link name="l{i}"><visual><geometry><mesh filename="{f}"/></geometry>'
        f"</visual></link>"
        for i, f in enumerate(filenames)
    )
    p = tmp_path / name
    p.write_text(f'<robot name="r">{links}</robot>')
    return p


def _problems(urdf, **kw):
    with pytest.raises(PreflightError) as e:
        check_urdf(urdf, **kw)
    return e.value.problems


def test_is_value_error():
    assert issubclass(PreflightError, ValueError)


def test_ok_relative_absolute_file_and_package(tmp_path):
    (tmp_path / "a.stl").write_text(STL)
    (tmp_path / "b.OBJ").write_text(OBJ)
    pkg = tmp_path / "pkg_root"
    pkg.mkdir()
    (pkg / "c.dae").write_text("<COLLADA/>")
    urdf = _urdf(
        tmp_path,
        "a.stl",
        str(tmp_path / "b.OBJ"),
        f"file://{tmp_path}/a.stl",
        "package://mypkg/c.dae",
    )
    check_urdf(urdf, packages={"mypkg": pkg})


def test_no_meshes_ok(tmp_path):
    p = tmp_path / "r.urdf"
    p.write_text('<robot name="r"><link name="a"/></robot>')
    check_urdf(p)


def test_missing_mesh(tmp_path):
    probs = _problems(_urdf(tmp_path, "nope.stl"))
    assert len(probs) == 1 and "nope.stl" in probs[0]


def test_unsupported_extension(tmp_path):
    (tmp_path / "a.fbx").write_text("x")
    probs = _problems(_urdf(tmp_path, "a.fbx"))
    assert len(probs) == 1 and "fbx" in probs[0]


def test_mujoco_mesh_extensions_are_target_specific(tmp_path):
    for name in ("visual.dae", "collision.msh"):
        (tmp_path / name).touch()
    urdf = _urdf(tmp_path, "visual.dae", "collision.msh")

    default = _problems(urdf)
    assert len(default) == 1 and "collision.msh" in default[0]
    mujoco = _problems(urdf, target="mujoco")
    assert len(mujoco) == 1 and "visual.dae" in mujoco[0]


def test_unsupported_scheme(tmp_path):
    probs = _problems(_urdf(tmp_path, "http://example.com/a.stl"))
    assert len(probs) == 1 and "http" in probs[0]


def test_unknown_package(tmp_path):
    probs = _problems(_urdf(tmp_path, "package://ghost/a.stl"))
    assert len(probs) == 1 and "ghost" in probs[0]


def test_package_given_but_file_missing(tmp_path):
    probs = _problems(_urdf(tmp_path, "package://p/a.stl"), packages={"p": tmp_path})
    assert len(probs) == 1 and "a.stl" in probs[0]


def test_obj_missing_mtl(tmp_path):
    (tmp_path / "a.obj").write_text("mtllib a.mtl\n" + OBJ)
    probs = _problems(_urdf(tmp_path, "a.obj"))
    assert len(probs) == 1 and "a.mtl" in probs[0]


def test_obj_with_mtl_ok(tmp_path):
    (tmp_path / "a.obj").write_text("mtllib a.mtl\n" + OBJ)
    (tmp_path / "a.mtl").write_text("newmtl m\n")
    check_urdf(_urdf(tmp_path, "a.obj"))


def test_lists_all_problems(tmp_path):
    (tmp_path / "a.fbx").write_text("x")
    (tmp_path / "b.obj").write_text("mtllib b.mtl\n" + OBJ)
    urdf = _urdf(
        tmp_path, "gone.stl", "a.fbx", "ftp://h/a.stl", "package://x/a.stl", "b.obj"
    )
    with pytest.raises(PreflightError) as e:
        check_urdf(urdf)
    assert len(e.value.problems) == 5
    for s in ("gone.stl", "fbx", "ftp", "x", "b.mtl"):
        assert s in str(e.value)


def test_collision_meshes_checked(tmp_path):
    p = tmp_path / "r.urdf"
    p.write_text(
        f'<robot name="r"><link name="a">{INERTIAL.format(mass=1)}<collision><geometry>'
        '<mesh filename="c.stl"/></geometry></collision></link></robot>'
    )
    probs = _problems(p)
    assert "c.stl" in probs[0]


@pytest.mark.parametrize("inertial", ["", INERTIAL.format(mass=0)],
                         ids=["missing-inertial", "zero-mass"])
def test_isaac_rejects_collision_link_without_positive_mass(tmp_path, inertial):
    urdf = tmp_path / "r.urdf"
    urdf.write_text(
        f'<robot name="r"><link name="drive_hub">{inertial}'
        '<collision><geometry><box size="1 1 1"/></geometry></collision>'
        '</link></robot>'
    )
    with pytest.raises(PreflightError, match="drive_hub"):
        check_urdf(urdf, target="isaac")


def test_unparsable_urdf(tmp_path):
    p = tmp_path / "bad.urdf"
    p.write_text("<robot")
    assert _problems(p)


def test_relative_package_path_is_relative_to_urdf_dir(tmp_path):
    pkg = tmp_path / "pkgs" / "p"
    pkg.mkdir(parents=True)
    (pkg / "m.stl").write_text(STL)
    src = tmp_path / "src"
    src.mkdir()
    urdf = _urdf(src, "package://p/m.stl")
    check_urdf(urdf, packages={"p": "../pkgs/p"})


def test_unexpanded_xacro_expression_in_names_is_reported(tmp_path):
    urdf = tmp_path / "x.urdf"
    urdf.write_text(
        '<robot name="r"><link name="${namespace}base_footprint"/>'
        '<link name="b"/>'
        '<joint name="${namespace}base_joint" type="fixed">'
        '<parent link="${namespace}base_footprint"/><child link="b"/>'
        "</joint></robot>"
    )
    problems = _problems(urdf)
    assert any("<link>" in p and "name" in p and "${namespace}base_footprint" in p
               for p in problems)
    assert any("<joint>" in p and "name" in p and "${namespace}base_joint" in p
               for p in problems)
    assert any("<parent>" in p and "link" in p for p in problems)


def test_unexpanded_xacro_substitution_arg_is_reported(tmp_path):
    urdf = tmp_path / "x.urdf"
    urdf.write_text(
        '<robot name="r"><link name="b"><visual><geometry>'
        '<mesh filename="$(find pkg)/m.stl"/></geometry></visual></link></robot>'
    )
    assert any("$(find pkg)" in p and "filename" in p for p in _problems(urdf))


def test_plain_dollar_without_expression_is_not_flagged(tmp_path):
    urdf = tmp_path / "x.urdf"
    urdf.write_text('<robot name="r"><link name="a$b"/></robot>')
    check_urdf(urdf)
