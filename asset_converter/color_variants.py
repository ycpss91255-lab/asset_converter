"""Author Isaac color variants in the root layer, above the converter payload."""

from __future__ import annotations

import tomllib
import xml.etree.ElementTree as ET
from pathlib import Path

from pxr import Gf, Sdf, Tf, Usd, UsdGeom, UsdPhysics, UsdShade

from asset_converter.convert import ConvertError


def _tables(table, key):
    values = table.get(key)
    if not isinstance(values, list) or not all(isinstance(v, dict) for v in values):
        raise ConvertError(f"{key}: expected an array of tables")
    return values


def _material_value(value, link, material_names):
    if isinstance(value, str):
        if value not in material_names:
            raise ConvertError(f"link {link!r}: unknown URDF material {value!r}")
        return value
    rgb = value.get("diffuse_rgb") if isinstance(value, dict) else None
    if not isinstance(rgb, list) or len(rgb) != 3:
        raise ConvertError(f"link {link!r}: expected material name or diffuse_rgb with 3 components")
    if not all(type(c) in (int, float) and 0 <= c <= 1 for c in rgb):
        raise ConvertError(f"link {link!r}: diffuse_rgb components must be numbers in [0, 1]")
    return tuple(rgb)


def _load_variants(path, link_names, material_names):
    try:
        with open(path, "rb") as source:
            config = tomllib.load(source)
    except (OSError, ValueError) as e:
        raise ConvertError(f"cannot read {path}: {e}") from e
    if config.get("schema_version") != "1.0":
        raise ConvertError("schema_version must be '1.0'")
    sets = _tables(config, "variant_set")
    if len(sets) != 1 or sets[0].get("name") != "color":
        raise ConvertError("expected exactly one variant_set named 'color'")
    color = sets[0]
    variants = {}
    for entry in _tables(color, "variant"):
        name = entry.get("name")
        if not isinstance(name, str) or not name:
            raise ConvertError("variant name must be a non-empty string")
        if name in variants:
            raise ConvertError(f"duplicate color variant {name!r}")
        bindings = {}
        for binding in _tables(entry, "bindings"):
            link = binding.get("link")
            if not isinstance(link, str) or link not in link_names:
                raise ConvertError(f"variant {name!r}: unknown link {link!r}")
            if link in bindings:
                raise ConvertError(f"variant {name!r}: duplicate binding for link {link!r}")
            bindings[link] = _material_value(binding.get("material"), link, material_names)
        variants[name] = bindings
    default = color.get("default")
    if default != "wood" or default not in variants:
        raise ConvertError(f"color default must select a declared 'wood' variant, got {default!r}")
    return variants


def _visuals_by_link(root, link_names):
    """Group renderable shapes by their closest URDF link in the Geometry tree."""
    visuals = {name: [] for name in link_names}
    geometry = root.GetChild("Geometry")
    if not geometry:
        return visuals
    for prim in Usd.PrimRange(geometry):
        if not prim.IsA(UsdGeom.Gprim) or prim.HasAPI(UsdPhysics.CollisionAPI):
            continue
        if UsdGeom.Imageable(prim).ComputePurpose() == UsdGeom.Tokens.guide:
            continue
        parent = prim.GetParent()
        while parent != geometry:
            name = parent.GetDisplayName() or parent.GetName()
            if parent.IsA(UsdGeom.Xform) and name in visuals:
                visuals[name].append(prim.GetPath())
                break
            parent = parent.GetParent()
    return visuals


def _preview_material(stage, path, rgb):
    material = UsdShade.Material.Define(stage, path)
    shader = UsdShade.Shader.Define(stage, path.AppendChild("PreviewSurface"))
    shader.CreateIdAttr("UsdPreviewSurface")
    shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*rgb))
    surface = shader.CreateOutput("surface", Sdf.ValueTypeNames.Token)
    material.CreateSurfaceOutput().ConnectToSource(surface)
    return material


def _material_paths(scope, predicate=Usd.PrimDefaultPredicate):
    if not scope:
        return {}
    return {
        prim.GetDisplayName() or prim.GetName(): prim.GetPath()
        for prim in scope.GetFilteredChildren(predicate) if prim.IsA(UsdShade.Material)
    }


def _named_materials(stage, root, usd_path, variants):
    paths = _material_paths(root.GetChild("Materials"))
    requested = {
        value for bindings in variants.values() for value in bindings.values()
        if isinstance(value, str)
    }
    missing = requested.difference(paths)
    if missing:
        # The converter puts all URDF definitions in the library, but only
        # materials used by the original visuals appear in the composed model.
        asset = "./Payload/MaterialsLibrary.usdc"
        library_file = usd_path.parent / asset
        library = Usd.Stage.Open(str(library_file)) if library_file.is_file() else None
        # The library's class prim makes its materials abstract until referenced.
        sources = _material_paths(
            library.GetDefaultPrim() if library else None, Usd.PrimIsActive & Usd.PrimIsDefined
        )
        scope = UsdGeom.Scope.Define(stage, root.GetPath().AppendChild("ColorMaterials"))
        for name in sorted(missing):
            if name not in sources:
                raise ConvertError(f"URDF material {name!r} missing in the USD material library")
            source = sources[name]
            path = scope.GetPath().AppendChild(f"urdf_{source.name}")
            material = UsdShade.Material.Define(stage, path)
            material.GetPrim().GetReferences().AddReference(asset, source)
            paths[name] = path
    return paths


def apply_color_variants(usd_path: Path, urdf: Path, config: str | Path) -> None:
    robot = ET.parse(urdf).getroot()
    link_names = {e.get("name") for e in robot.findall("link")}
    material_names = {
        e.get("name") for e in robot.findall("material") + robot.findall("link/visual/material")
    }
    variants = _load_variants(config, link_names, material_names)
    stage = Usd.Stage.Open(str(usd_path))
    root = stage.GetDefaultPrim()
    if not root:
        raise ConvertError(f"{usd_path}: no defaultPrim for color variants")
    visuals = _visuals_by_link(root, link_names)
    material_paths = _named_materials(stage, root, usd_path, variants)

    color = root.GetVariantSets().AddVariantSet("color")
    scope_path = root.GetPath().AppendChild("ColorMaterials")
    material_index = 0
    for name, bindings in variants.items():
        try:
            if not color.AddVariant(name) or not color.SetVariantSelection(name):
                raise ConvertError(f"cannot select color variant {name!r}")
            with color.GetVariantEditContext():
                for link, value in bindings.items():
                    if not visuals[link]:
                        raise ConvertError(f"link {link!r} has no visual geometry in the USD")
                    if isinstance(value, str):
                        material = UsdShade.Material.Get(stage, material_paths[value])
                    else:
                        UsdGeom.Scope.Define(stage, scope_path)
                        path = scope_path.AppendChild(f"color_{material_index}")
                        material = _preview_material(stage, path, value)
                        material_index += 1
                    for path in visuals[link]:
                        # This binding also covers a mesh's material subsets.
                        api = UsdShade.MaterialBindingAPI.Apply(stage.GetPrimAtPath(path))
                        if not api.Bind(material, UsdShade.Tokens.strongerThanDescendants):
                            raise ConvertError(f"variant {name!r}: cannot bind material to {path}")
        except Tf.ErrorException as e:
            raise ConvertError(f"{config}: cannot author color variant {name!r}: {e}") from e
    if not color.SetVariantSelection("wood"):
        raise ConvertError("cannot select default color variant 'wood'")
    if not stage.GetRootLayer().Save():
        raise ConvertError(f"cannot save color variants to {usd_path}")
