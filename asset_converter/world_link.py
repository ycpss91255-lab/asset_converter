"""World link handling (Gazebo-compatible rule).

* URDF has a link named ``world``  -> fixed base (converter output kept as is).
* URDF has no ``world`` link       -> floating base: the synthetic
  fixed joint from the root Xform to the base (``root_joint``, or named after
  the URDF joint when the root link has no inertial) is removed.

The decision is made by matching the link *name* ``world`` in the URDF, not by
the converter's ghost-link detection. A ``world`` link carrying inertial,
visual or collision elements is rejected.
"""

from __future__ import annotations

import xml.etree.ElementTree as ET
from pathlib import Path
from typing import TYPE_CHECKING

from asset_converter.ir.model import Robot

if TYPE_CHECKING:
    from pxr import Usd

WORLD_LINK_NAME = "world"
_FORBIDDEN_CHILDREN = ("inertial", "visual", "collision")


class WorldLinkError(ValueError):
    """The URDF violates the world link rules."""


def urdf_has_world_link(urdf_path: str | Path | ET.Element | Robot) -> bool:
    """Return True if the URDF file, parsed root or Robot declares a link named ``world``.

    Raises WorldLinkError if that link has inertial/visual/collision elements.
    """
    if isinstance(urdf_path, Robot):
        for link in urdf_path.links:
            if link.name == WORLD_LINK_NAME:
                children = (link.inertial, link.visuals, link.collisions)
                _check_world_children([tag for tag, child in zip(_FORBIDDEN_CHILDREN, children)
                                       if child])
                return True
        return False
    if isinstance(urdf_path, ET.Element):
        root = urdf_path
    else:
        try:
            root = ET.parse(urdf_path).getroot()
        except ET.ParseError as e:
            raise WorldLinkError(f"cannot parse URDF {urdf_path}: {e}") from e

    found = False
    for link in root.iter("link"):
        if link.get("name") != WORLD_LINK_NAME:
            continue
        found = True
        bad = [c for c in _FORBIDDEN_CHILDREN if link.find(c) is not None]
        _check_world_children(bad)
    return found


def _check_world_children(bad):
    if bad:
        raise WorldLinkError(f"'{WORLD_LINK_NAME}' link must be empty, found: {', '.join(bad)}")


def find_synthetic_root_joint(stage: Usd.Stage) -> Usd.Prim | None:
    """Locate the fixed joint that anchors the base to the root Xform, or None.

    It is a PhysicsFixedJoint whose body0 is the defaultPrim (an Xform without
    RigidBodyAPI, so UsdPhysics anchors that end to the world). The converter
    names it ``root_joint`` when the root link is a ghost link, but when the
    root link has no inertial (e.g. TurtleBot3 ``base_footprint``) it is named
    after the URDF joint, so the name is not checked. A real fixed joint
    between two links has a link as body0, so it is not matched.
    """
    from pxr import UsdPhysics

    default = stage.GetDefaultPrim()
    if not default or default.HasAPI(UsdPhysics.RigidBodyAPI):
        return None
    for prim in stage.Traverse():
        joint = UsdPhysics.FixedJoint(prim)
        if not joint:
            continue
        if list(joint.GetBody0Rel().GetTargets()) == [default.GetPath()]:
            return prim
    return None


def remove_synthetic_root_joint(stage: Usd.Stage) -> bool:
    """Remove ``root_joint`` from every layer that defines it.

    Edits the layers in place (does not save them). Returns True if removed.
    """
    prim = find_synthetic_root_joint(stage)
    if prim is None:
        return False
    for spec in list(prim.GetPrimStack()):
        parent = spec.nameParent
        if parent is not None:
            del parent.nameChildren[spec.name]
    return True


def apply_world_link_rule(urdf_path: str | Path | Robot, usd_path: str | Path) -> bool:
    """Apply the world link rule to converter output, saving edited layers.

    Returns True if ``root_joint`` was removed (floating base).
    """
    from pxr import Usd

    has_world = urdf_has_world_link(urdf_path)
    stage = Usd.Stage.Open(str(usd_path))
    if stage is None:
        raise WorldLinkError(f"cannot open USD {usd_path}")
    if has_world:
        return False

    prim = find_synthetic_root_joint(stage)
    layers = {s.layer for s in prim.GetPrimStack()} if prim else set()
    removed = remove_synthetic_root_joint(stage)
    for layer in layers:
        layer.Save()
    return removed
