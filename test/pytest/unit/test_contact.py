import textwrap

import pytest
from pxr import Usd, UsdPhysics, UsdShade

from asset_converter.contact import ContactError, apply_contact, load_contact
from asset_converter.convert import convert_urdf

_INERTIAL = (
    '<inertial><mass value="1"/>'
    '<inertia ixx="1" ixy="0" ixz="0" iyy="1" iyz="0" izz="1"/></inertial>'
)
_BOX = '<geometry><box size="1 1 1"/></geometry>'

# base_link: 2 collisions; w-1 (sanitized prim name): 1; nocol: none.
_URDF = f"""<?xml version="1.0"?>
<robot name="r">
  <link name="base_link">{_INERTIAL}
    <collision>{_BOX}</collision><collision>{_BOX}</collision></link>
  <link name="w-1">{_INERTIAL}<collision>{_BOX}</collision></link>
  <link name="nocol">{_INERTIAL}</link>
  <joint name="j" type="continuous"><parent link="base_link"/>
    <child link="w-1"/><axis xyz="0 0 1"/></joint>
  <joint name="k" type="fixed"><parent link="base_link"/>
    <child link="nocol"/></joint>
</robot>"""


def _toml(tmp_path, body, name="contact.toml"):
    p = tmp_path / name
    p.write_text('schema_version = "1.0"\n' + textwrap.dedent(body))
    return p


def _convert(tmp_path, contact=None, out="out"):
    urdf = tmp_path / "r.urdf"
    urdf.write_text(_URDF)
    return convert_urdf(urdf, tmp_path / out, contact=contact)


def _link_name(prim):
    return prim.GetDisplayName() or prim.GetName()


def _frictions(usd_path):
    """{URDF link: [(static, dynamic), ...]} read from the bound materials."""
    stage = Usd.Stage.Open(str(usd_path))
    result = {}
    for prim in stage.Traverse():
        if not prim.HasAPI(UsdPhysics.CollisionAPI):
            continue
        owner = prim.GetParent()
        while not owner.HasAPI(UsdPhysics.RigidBodyAPI):
            owner = owner.GetParent()
        material, _ = UsdShade.MaterialBindingAPI(prim).ComputeBoundMaterial("physics")
        api = UsdPhysics.MaterialAPI(material.GetPrim())
        assert api, f"{prim.GetPath()}: bound material has no MaterialAPI"
        result.setdefault(_link_name(owner), []).append(
            (api.GetStaticFrictionAttr().Get(), api.GetDynamicFrictionAttr().Get())
        )
    return result


def test_listed_link_gets_friction_and_others_default_to_one(tmp_path):
    contact = _toml(
        tmp_path,
        """
        [[link]]
        link = "w-1"
        friction = 0.9
        [link.extras]
        note = "anything"
        """,
    )
    result = _frictions(_convert(tmp_path, contact))
    assert result["w-1"] == [pytest.approx((0.9, 0.9))]  # float32 attrs
    assert result["base_link"] == [(1.0, 1.0), (1.0, 1.0)]
    assert "nocol" not in result  # no collision, nothing to bind


def test_no_contact_file_writes_explicit_one(tmp_path):
    result = _frictions(_convert(tmp_path))
    assert result == {"base_link": [(1.0, 1.0)] * 2, "w-1": [(1.0, 1.0)]}


def test_zero_friction_is_valid(tmp_path):
    contact = _toml(tmp_path, '[[link]]\nlink = "base_link"\nfriction = 0\n')
    assert _frictions(_convert(tmp_path, contact))["base_link"] == [(0.0, 0.0)] * 2


def test_binding_uses_physics_purpose_and_material_api(tmp_path):
    contact = _toml(tmp_path, '[[link]]\nlink = "w-1"\nfriction = 0.5\n')
    stage = Usd.Stage.Open(str(_convert(tmp_path, contact)))
    bound = [
        p for p in stage.Traverse() if p.HasRelationship("material:binding:physics")
    ]
    assert len(bound) == 3  # every collision
    for p in bound:
        assert not p.HasRelationship("material:binding")  # physics purpose only


def test_same_input_is_byte_identical(tmp_path):
    contact = _toml(tmp_path, '[[link]]\nlink = "w-1"\nfriction = 0.9\n')
    a = _convert(tmp_path, contact, "a").parent
    b = _convert(tmp_path, contact, "b").parent
    files = sorted(p.relative_to(a) for p in a.rglob("*") if p.is_file())
    assert files == sorted(p.relative_to(b) for p in b.rglob("*") if p.is_file())
    for f in files:
        assert (a / f).read_bytes() == (b / f).read_bytes(), f


@pytest.mark.parametrize(
    "body, needle",
    [
        ('[[link]]\nlink = "ghost"\nfriction = 1\n', "link 'ghost'"),
        (
            '[[link]]\nlink = "w-1"\nfriction = 1\n'
            '[[link]]\nlink = "w-1"\nfriction = 2\n',
            "link[1].link: duplicate",
        ),
        ('[[link]]\nlink = "world"\nfriction = 1\n', "link[0].link: must not be"),
        ('[[link]]\nlink = "w-1"\n', "link[0].friction: missing"),
        ('[[link]]\nlink = "w-1"\nfriction = -0.1\n', "link[0].friction"),
        ('[[link]]\nlink = "w-1"\nfriction = nan\n', "link[0].friction"),
        ('[[link]]\nlink = "w-1"\nfriction = inf\n', "link[0].friction"),
        ('[[link]]\nlink = "w-1"\nfriction = "0.9"\n', "link[0].friction"),
        ('[[link]]\nlink = "w-1"\nfriction = 1\nmu = 2\n', "link[0].mu: unknown"),
        ('[[link]]\nfriction = 1\n', "link[0].link: missing"),
        ('bogus = 1\n', "bogus: unknown field"),
    ],
)
def test_invalid_contact_fails_naming_the_field(tmp_path, body, needle):
    contact = _toml(tmp_path, body)
    with pytest.raises(ContactError, match="contact.toml") as e:
        _convert(tmp_path, contact)
    assert needle in str(e.value)


@pytest.mark.parametrize("header", ["", 'schema_version = "2.0"\n'])
def test_bad_schema_version(tmp_path, header):
    p = tmp_path / "contact.toml"
    p.write_text(header)
    with pytest.raises(ContactError, match="schema_version"):
        load_contact(p)


def test_all_errors_listed_at_once(tmp_path):
    contact = _toml(
        tmp_path,
        """
        [[link]]
        link = "world"
        friction = -1
        [[link]]
        link = "ghost"
        """,
    )
    with pytest.raises(ContactError) as e:
        _convert(tmp_path, contact)
    msg = str(e.value)
    assert "link[0].link" in msg and "link[0].friction" in msg
    assert "link[1].friction: missing" in msg


def test_unknown_link_reported_after_syntax_errors_fixed(tmp_path):
    contact = _toml(
        tmp_path,
        """
        [[link]]
        link = "ghost"
        friction = 1
        [[link]]
        link = "w-1"
        friction = -2
        """,
    )
    usd = _convert(tmp_path)
    with pytest.raises(ContactError) as e:
        apply_contact(usd, contact)
    # syntax errors stop before the USD is consulted; fix them first
    assert "link[1].friction" in str(e.value)
    contact.write_text(contact.read_text().replace("-2", "2"))
    with pytest.raises(ContactError, match="link 'ghost'"):
        apply_contact(usd, contact)


def test_invalid_toml_and_missing_file(tmp_path):
    bad = tmp_path / "bad.toml"
    bad.write_text("not = = toml")
    with pytest.raises(ContactError, match="invalid TOML"):
        load_contact(bad)
    with pytest.raises(ContactError, match="cannot read"):
        load_contact(tmp_path / "nope.toml")


def test_invalid_contact_fails_before_conversion(tmp_path):
    contact = _toml(tmp_path, '[[link]]\nlink = "w-1"\n')
    with pytest.raises(ContactError):
        _convert(tmp_path, contact)
    assert not (tmp_path / "out").exists()


def test_load_contact_ok(tmp_path):
    contact = _toml(
        tmp_path,
        '[[link]]\nlink = "a"\nfriction = 2\n[[link]]\nlink = "b"\nfriction = 0.5\n',
    )
    assert load_contact(contact) == {"a": 2.0, "b": 0.5}


def test_link_without_collision_is_an_error_not_silently_skipped(tmp_path):
    contact = _toml(
        tmp_path,
        """
        [[link]]
        link = "w-1"
        friction = 0.9
        [[link]]
        link = "nocol"
        friction = 0.5
        """,
    )
    usd = _convert(tmp_path)
    with pytest.raises(ContactError) as e:
        apply_contact(usd, contact)
    msg = str(e.value)
    assert "link[1].link" in msg and "'nocol'" in msg
    assert "no collision" in msg
    with pytest.raises(ContactError, match="no collision"):
        _convert(tmp_path, contact, out="out2")


def test_link_without_collision_in_mapping_is_an_error(tmp_path):
    usd = _convert(tmp_path)
    with pytest.raises(ContactError, match="'nocol'.*no collision"):
        apply_contact(usd, {"nocol": 0.5})
