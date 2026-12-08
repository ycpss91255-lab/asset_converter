"""Author URDF mesh collision intent in the converter's physics payload."""

import warnings
from collections import Counter, defaultdict

from pxr import Sdf, Usd, UsdGeom, UsdPhysics

from asset_converter.contact_usd import _link_name, _owner_link
from asset_converter.convert import ConvertError
from asset_converter.ir.collision import Approximation
from asset_converter.usd_layers import edit_target_for_layer


_TOKENS = {
    Approximation.HULL: UsdPhysics.Tokens.convexHull,
    Approximation.DECOMPOSITION: UsdPhysics.Tokens.convexDecomposition,
    Approximation.NONE: UsdPhysics.Tokens.none,
}


def _collision_groups(stage, links):
    # One URDF geometry can produce multiple mesh prims under a single Xform.
    groups = defaultdict(dict)
    for prim in stage.Traverse():
        if not prim.HasAPI(UsdPhysics.CollisionAPI):
            continue
        group = prim
        parent = group.GetParent()
        while parent and not parent.IsPseudoRoot():
            if parent.IsA(UsdGeom.Xform) and _link_name(parent) in links:
                groups[_link_name(parent)].setdefault(group, []).append(prim)
                break
            group, parent = parent, parent.GetParent()
    return groups


def _mapped_shapes(shapes, groups):
    # Named geometry may have a sanitized prim identifier and a URDF display
    # name. For unnamed geometry 0.4.0 authors siblings in URDF order.
    if len(shapes) != len(groups):
        raise ConvertError(f"cannot match URDF collision geometry on link {shapes[0].link!r}")

    by_name = defaultdict(list)
    for group in groups:
        by_name[_link_name(group)].append(group)
    source_names = Counter(s.name for s in shapes if s.name)
    matches = {s.index: by_name[s.name][0] for s in shapes
               if source_names[s.name] == 1 and len(by_name[s.name]) == 1}
    # Use Geometry.usda's authored sibling order for generated names. A
    # stronger physics opinion can change the composed traversal order.
    parent = next(iter(groups)).GetParent()
    geometry = next((spec for spec in parent.GetPrimStack()
                     if spec.layer.GetDisplayName() == "Geometry.usda"), None)
    if geometry is None:
        raise ConvertError(f"cannot find geometry for {parent.GetPath()} in Geometry.usda")
    remaining = set(groups) - set(matches.values())
    ordered = (parent.GetChild(name) for name in geometry.nameChildren.keys())
    unnamed = (group for group in ordered if group in remaining)
    for shape in shapes:
        group = matches.get(shape.index)
        if group is None:
            group = next(unnamed, None)
        if group is None:
            raise ConvertError(f"cannot match URDF collision {shape.label} to a USD prim")
        yield shape, groups[group]


def _apply(prim, shape, stage, layer):
    if not prim.IsA(UsdGeom.Mesh):
        if shape.requested is not None:
            warnings.warn(f"{shape.label}: skipping mesh approximation {shape.requested} "
                          f"on {prim.GetTypeName()} primitive", stacklevel=2)
        return
    if shape.approximation == Approximation.NONE:
        owner = _owner_link(prim)
        body = UsdPhysics.RigidBodyAPI(owner) if owner else None
        if body and body.GetRigidBodyEnabledAttr().Get() and not body.GetKinematicEnabledAttr().Get():
            raise ConvertError(f"{shape.label}: approximation 'none' requires a static or kinematic body")
    with Usd.EditContext(stage, edit_target_for_layer(prim, layer, ConvertError)):
        api = UsdPhysics.MeshCollisionAPI.Apply(prim)
        api.GetApproximationAttr().Set(_TOKENS[shape.approximation])


def apply_mesh_approximations(usd_path, collisions):
    if not any(c.mesh or c.requested for shapes in collisions.values() for c in shapes):
        return
    stage = Usd.Stage.Open(str(usd_path))
    layer = Sdf.Layer.FindOrOpen(str(usd_path.parent / "Payload" / "Physics.usda"))
    groups = _collision_groups(stage, collisions)
    for link, shapes in collisions.items():
        if not any(c.mesh or c.requested for c in shapes):
            continue
        for shape, prims in _mapped_shapes(shapes, groups[link]):
            for prim in prims:
                _apply(prim, shape, stage, layer)
    if layer.dirty:
        layer.Save()
