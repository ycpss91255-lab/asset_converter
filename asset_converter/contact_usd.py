"""Author USD friction materials and bindings for URDF links.

For EVERY link that has a collision, a ``UsdPhysics.MaterialAPI`` material
(``staticFriction = dynamicFriction = friction``) is bound to its collision
prims through ``material:binding:physics``. Listing a link that has no
collision is an error (the friction would have nowhere to go). Links without an entry, and the
absence of a contact file, get ``DEFAULT_FRICTION`` (1.0), written explicitly:
Isaac does not default to 1.0 when nothing is bound.

Links are the prims with ``PhysicsRigidBodyAPI`` (urdf-usd-converter nests
child links under their parent link prim), identified by URDF name via
``displayName``. A collision belongs to its nearest rigid-body ancestor.
Materials are shared per friction value (``/<root>/PhysicsMaterials``) and
authored, together with the bindings, in the layer that carries the
collision's physics opinions (Payload/Physics.usda). Output is deterministic.
"""

from __future__ import annotations

from pathlib import Path
from typing import Mapping

from pxr import Tf, Usd, UsdPhysics, UsdShade

from asset_converter.contact import (
    ContactError, DEFAULT_FRICTION, MATERIALS_SCOPE, PHYSICS_PURPOSE, _format, _parse,
)
from asset_converter.usd_layers import edit_target_for_layer


def _link_name(prim: Usd.Prim) -> str:
    return prim.GetDisplayName() or prim.GetName()


def _owner_link(prim: Usd.Prim) -> Usd.Prim | None:
    parent = prim.GetParent()
    while parent and not parent.IsPseudoRoot():
        if parent.HasAPI(UsdPhysics.RigidBodyAPI):
            return parent
        parent = parent.GetParent()
    return None


def _strongest_target(prim: Usd.Prim) -> Usd.EditTarget:
    """Edit target for the strongest layer with an opinion on the prim.

    For converter output that is Payload/Physics.usda (see usd_layers).
    """
    return edit_target_for_layer(prim, prim.GetPrimStack()[0].layer, ContactError)


def _material_name(friction: float) -> str:
    text = repr(friction).replace("-", "m").replace("+", "p").replace(".", "_")
    return Tf.MakeValidIdentifier(f"friction_{text}")


def apply_contact(
    usd_path: str | Path,
    contact: str | Path | Mapping[str, float] | None = None,
) -> dict[str, float]:
    """Bind friction materials to every link's collision, save edited layers.

    ``contact`` is a contact.toml path, an already loaded {link: friction}
    mapping, or None (everything 1.0). Returns {URDF link name: friction}
    for every link that has a collision.
    """
    if contact is None:
        overrides, errors, index = {}, [], {}
    elif isinstance(contact, Mapping):
        overrides, errors, index = dict(contact), [], {}
    else:
        overrides, errors, index = _parse(contact)
    label = contact if isinstance(contact, (str, Path)) else "contact"

    try:
        stage = Usd.Stage.Open(str(usd_path))
    except Tf.ErrorException as e:
        raise ContactError(f"cannot open USD {usd_path}") from e

    links = {
        _link_name(p) for p in stage.Traverse() if p.HasAPI(UsdPhysics.RigidBodyAPI)
    }
    for name in sorted(set(overrides) - links):
        errors.append(f"link {name!r}: no such link in {usd_path}")
    with_collision = {
        _link_name(o)
        for p in stage.Traverse()
        if p.HasAPI(UsdPhysics.CollisionAPI) and (o := _owner_link(p))
    }
    for name in sorted((set(overrides) & links) - with_collision):
        where = f"link[{index[name]}].link" if name in index else "link"
        errors.append(
            f"{where}: link {name!r} has no collision, "
            "friction has nowhere to be written"
        )
    if errors:
        raise ContactError(_format(label, errors))

    # (collision prim, link name or None) in deterministic traversal order.
    collisions = []
    for prim in stage.Traverse():
        if prim.HasAPI(UsdPhysics.CollisionAPI):
            owner = _owner_link(prim)
            collisions.append((prim, _link_name(owner) if owner else None))

    applied: dict[str, float] = {}
    if not collisions:
        return applied
    root = stage.GetDefaultPrim()
    if not root:
        raise ContactError(f"{usd_path}: no defaultPrim")

    materials: dict[float, UsdShade.Material] = {}
    with Usd.EditContext(stage, _strongest_target(collisions[0][0])):
        stage.DefinePrim(root.GetPath().AppendChild(MATERIALS_SCOPE), "Scope")
    for prim, link in collisions:
        friction = overrides.get(link, DEFAULT_FRICTION)
        with Usd.EditContext(stage, _strongest_target(prim)):
            if friction not in materials:
                path = root.GetPath().AppendPath(
                    f"{MATERIALS_SCOPE}/{_material_name(friction)}"
                )
                material = UsdShade.Material.Define(stage, path)
                api = UsdPhysics.MaterialAPI.Apply(material.GetPrim())
                api.CreateStaticFrictionAttr().Set(friction)
                api.CreateDynamicFrictionAttr().Set(friction)
                materials[friction] = material
            UsdShade.MaterialBindingAPI.Apply(prim).Bind(
                materials[friction],
                UsdShade.Tokens.weakerThanDescendants,
                PHYSICS_PURPOSE,
            )
        if link is not None:
            applied[link] = friction

    for layer in stage.GetUsedLayers():
        if layer.dirty and not layer.anonymous:
            layer.Save()
    return applied
