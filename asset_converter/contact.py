"""Per-link contact friction from ``config/contact.toml`` (asset_converter#78).

Format (decided in sim_asset#100)::

    schema_version = "1.0"

    [[link]]
    link = "wheel_left_link"   # URDF link name, at most once, not "world"
    friction = 0.9             # required, finite, >= 0

    [link.extras]              # optional, not checked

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

import math
import tomllib
from pathlib import Path
from typing import Mapping

from pxr import Tf, Usd, UsdPhysics, UsdShade

SCHEMA_VERSION = "1.0"
DEFAULT_FRICTION = 1.0
WORLD_LINK = "world"
MATERIALS_SCOPE = "PhysicsMaterials"
PHYSICS_PURPOSE = "physics"  # material:binding:physics

_TOP_KEYS = {"schema_version", "link"}
_LINK_KEYS = {"link", "friction", "extras"}


class ContactError(ValueError):
    """Invalid contact.toml or contact/USD mismatch (all problems listed)."""


def _parse(path: str | Path) -> tuple[dict[str, float], list[str], dict[str, int]]:
    errors: list[str] = []
    try:
        with open(path, "rb") as f:
            data = tomllib.load(f)
    except OSError as e:
        raise ContactError(f"cannot read {path}: {e}") from e
    except tomllib.TOMLDecodeError as e:
        raise ContactError(f"{path}: invalid TOML: {e}") from e

    if "schema_version" not in data:
        errors.append("schema_version: missing")
    elif data["schema_version"] != SCHEMA_VERSION:
        errors.append(
            f"schema_version: must be {SCHEMA_VERSION!r}, "
            f"got {data['schema_version']!r}"
        )
    for key in sorted(set(data) - _TOP_KEYS):
        errors.append(f"{key}: unknown field")

    links = data.get("link", [])
    entries: dict[str, float] = {}
    index: dict[str, int] = {}  # link name -> its [[link]] position
    seen: set[str] = set()
    if not isinstance(links, list) or not all(isinstance(x, dict) for x in links):
        errors.append("link: must be an array of tables ([[link]])")
        return entries, errors, index

    for i, entry in enumerate(links):
        where = f"link[{i}]"
        for key in sorted(set(entry) - _LINK_KEYS):
            errors.append(f"{where}.{key}: unknown field")
        if "extras" in entry and not isinstance(entry["extras"], dict):
            errors.append(f"{where}.extras: must be a table")

        name = entry.get("link")
        if "link" not in entry:
            errors.append(f"{where}.link: missing")
            name = None
        elif not isinstance(name, str) or not name:
            errors.append(f"{where}.link: must be a non-empty string")
            name = None
        elif name == WORLD_LINK:
            errors.append(f"{where}.link: must not be {WORLD_LINK!r}")
            name = None
        elif name in seen:
            errors.append(f"{where}.link: duplicate link {name!r}")
            name = None
        else:
            seen.add(name)
            index[name] = i

        value = entry.get("friction")
        if "friction" not in entry:
            errors.append(f"{where}.friction: missing")
        elif isinstance(value, bool) or not isinstance(value, (int, float)):
            errors.append(f"{where}.friction: must be a number, got {value!r}")
        elif not math.isfinite(value) or value < 0:
            errors.append(f"{where}.friction: must be finite and >= 0, got {value!r}")
        elif name is not None:
            entries[name] = float(value)
    return entries, errors, index


def load_contact(path: str | Path) -> dict[str, float]:
    """Parse and validate contact.toml -> {link name: friction}.

    Raises ContactError listing every problem, each naming its field.
    """
    entries, errors, _ = _parse(path)
    if errors:
        raise ContactError(_format(path, errors))
    return entries


def _format(path: object, errors: list[str]) -> str:
    return f"{path}: {len(errors)} error(s):\n  " + "\n  ".join(errors)


def _link_name(prim: Usd.Prim) -> str:
    return prim.GetDisplayName() or prim.GetName()


def _owner_link(prim: Usd.Prim) -> Usd.Prim | None:
    parent = prim.GetParent()
    while parent and not parent.IsPseudoRoot():
        if parent.HasAPI(UsdPhysics.RigidBodyAPI):
            return parent
        parent = parent.GetParent()
    return None


def _layer_target(prim: Usd.Prim) -> Usd.EditTarget:
    """Edit target for the strongest layer with an opinion on the prim.

    For converter output that is Payload/Physics.usda, which is a sublayer of
    a payload and so not in the stage's local layer stack; the target is built
    from the prim index node that contributes it (as in drive.py).
    """
    layer = prim.GetPrimStack()[0].layer
    stage = prim.GetStage()
    if layer in stage.GetLayerStack():
        return Usd.EditTarget(layer)
    for node in prim.GetPrimIndex().rootNode.children:
        if layer in node.layerStack.layers:
            return Usd.EditTarget(layer, node)
    raise ContactError(f"{prim.GetPath()}: cannot target layer {layer.identifier}")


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
    with Usd.EditContext(stage, _layer_target(collisions[0][0])):
        stage.DefinePrim(root.GetPath().AppendChild(MATERIALS_SCOPE), "Scope")
    for prim, link in collisions:
        friction = overrides.get(link, DEFAULT_FRICTION)
        with Usd.EditContext(stage, _layer_target(prim)):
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
