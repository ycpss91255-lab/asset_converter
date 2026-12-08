import shutil
import xml.etree.ElementTree as ET

import pytest

from asset_converter.contact import ContactError
from asset_converter.convert import convert_model


pytestmark = pytest.mark.skipif(shutil.which("gz") is None, reason="gz is missing from PATH")


def _contact(tmp_path, body):
    path = tmp_path / "contact.toml"
    path.write_text('schema_version = "1.0"\n' + body)
    return path


def _assert_friction(collision, expected):
    nodes = collision.findall("surface/friction/ode")
    assert len(nodes) == 1, ET.tostring(collision, encoding="unicode")
    ode = nodes[0]
    assert sorted(field.tag for field in ode) == ["mu", "mu2"]
    assert float(ode.findtext("mu")) == float(ode.findtext("mu2")) == expected


@pytest.mark.parametrize("override", [None, 0, 0.625], ids=["no-file", "zero", "fraction"])
def test_friction_on_every_collision(gazebo_model, tmp_path, override):
    # Distinct URDF coefficients make an accidental pass-through observable
    # even if the installed sdformat normally emits its own defaults.
    tree = ET.parse(gazebo_model)
    gazebo = ET.SubElement(tree.getroot(), "gazebo", reference="base")
    ET.SubElement(gazebo, "mu1").text = "0.2"
    ET.SubElement(gazebo, "mu2").text = "0.3"
    tree.write(gazebo_model)

    contact = None
    if override is not None:
        contact = _contact(
            tmp_path, f'[[link]]\nlink = "base"\nfriction = {override}\n'
            '[link.extras]\nfdir1 = [1, 0, 0]\nslip1 = 0.2\n'
            'torsional_friction = 0.3\nrestitution_coefficient = 0.4\n',
        )
    product = convert_model("gazebo", gazebo_model, tmp_path / "out", contact=contact)
    model = ET.parse(product).find("model")
    base = model.findall("link[@name='base']/collision")
    forearm = model.findall("link[@name='forearm']/collision")
    assert (len(base), len(forearm)) == (2, 1)
    for collision in base:
        _assert_friction(collision, 1.0 if override is None else override)
        assert collision.find("surface/friction/torsional") is None
        assert collision.find("surface/bounce/restitution_coefficient") is None
    _assert_friction(forearm[0], 1.0)


@pytest.mark.parametrize(("listed", "parent_mu", "child_mu"), [
    ("mount", 1.0, 0.75),
    ("forearm", 0.75, 1.0),
])
def test_fixed_joint_collisions_use_source_link_friction(
    gazebo_model, tmp_path, listed, parent_mu, child_mu,
):
    tree = ET.parse(gazebo_model)
    tree.getroot().remove(tree.find("gazebo[@reference='mount_joint']"))
    mount = tree.find("link[@name='mount']")
    mount.append(ET.fromstring('<collision><geometry><sphere radius="0.1"/></geometry></collision>'))
    tree.write(gazebo_model)
    contact = _contact(tmp_path, f'[[link]]\nlink = "{listed}"\nfriction = 0.75\n')

    product = convert_model("gazebo", gazebo_model, tmp_path / "out", contact=contact)
    # Identify original collisions by shape, independent of sdformat's naming.
    collisions = ET.parse(product).findall("model/link[@name!='base']/collision")
    assert len(collisions) == 2
    parent, = [c for c in collisions if c.find("geometry/cylinder") is not None]
    child, = [c for c in collisions if c.find("geometry/sphere") is not None]
    _assert_friction(parent, parent_mu)
    _assert_friction(child, child_mu)


@pytest.mark.parametrize(("name", "diagnostic"), [
    ("ghost", "link 'ghost'"),
    ("mount", "no collision"),
])
def test_invalid_contact_link_fails_before_publication(gazebo_model, tmp_path, name, diagnostic):
    contact = _contact(
        tmp_path, '[[link]]\nlink = "base"\nfriction = 0.5\n'
        f'[[link]]\nlink = "{name}"\nfriction = 1\n',
    )
    out = tmp_path / "out"
    with pytest.raises(ContactError, match="contact.toml") as exc:
        convert_model("gazebo", gazebo_model, out, contact=contact)
    assert name in str(exc.value) and diagnostic in str(exc.value)
    assert not out.exists()
