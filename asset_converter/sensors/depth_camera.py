"""Isaac-native depth camera authored with pure pxr (design: asset_converter#48).

A ``depth_camera`` is a standard ``UsdGeom.Camera`` (:func:`author_camera`,
unchanged) plus one ``RenderProduct`` (asset_converter#46, #22 measurements):

* prim metadata ``apiSchemas`` contains ``OmniSensorDepthSensorSingleViewAPI``
  (the schema is not registered in usd-core, so the listOp is written
  directly);
* ``resolution`` is the (width, height) from the parameters;
* a ``camera`` relationship with exactly one target, the Camera;
* ``orderedVars`` targeting existing ``RenderVar`` prims whose ``sourceName``
  equals the prim name (``DistanceToImagePlaneSD`` at least). Without
  ``orderedVars`` Isaac silently discards the RenderProduct and rebuilds its
  own, so the written resolution and settings are lost while data still flows;
* the RenderProduct must not live under ``/Render`` (Isaac skips those).

The RenderProduct and its RenderVars are authored next to the camera, as
``<camera>_RenderProduct`` with the vars as its children.

Isaac reports ``depth_min_m`` and ``depth_max_m`` as conversion-loss.
In the Isaac Sim 6.2 experiment (#163), setting the disparity post-processing
cutoffs ``depthSensor:minDistance`` and ``depthSensor:maxDistance`` to 0.6 and
6.0 m left ideal depth readings at both 0.3 and 10 m unaffected.
The camera's ``clippingRange`` controls render clipping.
"""

from __future__ import annotations

from typing import Sequence

from pxr import Gf, Sdf, Usd, UsdGeom, UsdRender

from asset_converter.sensors.camera import CameraError, author_camera

DEPTH_API = "OmniSensorDepthSensorSingleViewAPI"
RENDER_VARS = ("DistanceToImagePlaneSD",)
_RENDER_ROOT = Sdf.Path("/Render")


class DepthCameraError(CameraError):
    """The depth camera cannot be authored, or fails the depth-camera rules."""


def _api_items(prim: Usd.Prim) -> list[str]:
    op = prim.GetMetadata("apiSchemas")
    return list(op.GetAddedOrExplicitItems()) if op else []


def _check_product_path(stage: Usd.Stage, path: Sdf.Path) -> None:
    if path.HasPrefix(_RENDER_ROOT):
        raise DepthCameraError(
            f"RenderProduct {path} must not be under /Render (Isaac skips it)")
    if stage.GetPrimAtPath(path):
        raise DepthCameraError(f"RenderProduct prim {path} already exists")


def author_depth_camera(
    stage: Usd.Stage,
    link_path: str | Sdf.Path,
    name: str,
    width_px: int,
    height_px: int,
    horizontal_fov_rad: float,
    clip_near_m: float,
    clip_far_m: float,
    translation: Sequence[float] = (0.0, 0.0, 0.0),
    orientation: Sequence[float] | None = None,
    render_product_path: str | Sdf.Path | None = None,
) -> Usd.Prim:
    """Author a Camera plus its depth RenderProduct; return the Camera prim.

    ``render_product_path`` defaults to ``<link>/<name>_RenderProduct``.
    Raises :class:`DepthCameraError` (or ``CameraError`` for camera
    parameters) and authors nothing on failure.
    """
    link = Sdf.Path(link_path)
    product_path = (Sdf.Path(render_product_path) if render_product_path
                    else link.AppendChild(f"{name}_RenderProduct"))
    _check_product_path(stage, product_path)
    parent = stage.GetPrimAtPath(product_path.GetParentPath())
    if not parent:
        raise DepthCameraError(
            f"parent of RenderProduct {product_path} does not exist")

    cam = author_camera(stage, link, name, width_px, height_px,
                        horizontal_fov_rad, clip_near_m, clip_far_m,
                        translation, orientation)

    product = UsdRender.Product.Define(stage, product_path)
    prim = product.GetPrim()
    prim.SetMetadata("apiSchemas", Sdf.TokenListOp.CreateExplicit([DEPTH_API]))
    product.CreateResolutionAttr().Set(Gf.Vec2i(width_px, height_px))
    product.CreateCameraRel().SetTargets([cam.GetPath()])
    var_paths = []
    for var_name in RENDER_VARS:
        var = UsdRender.Var.Define(stage, product_path.AppendChild(var_name))
        var.CreateSourceNameAttr().Set(var_name)
        var_paths.append(var.GetPath())
    product.CreateOrderedVarsRel().SetTargets(var_paths)
    return cam


def _depth_products(camera: Usd.Prim) -> list[Usd.Prim]:
    """RenderProducts that make ``camera`` a depth camera (#46 rule)."""
    out = []
    for prim in camera.GetStage().Traverse():
        if prim.GetTypeName() != "RenderProduct":
            continue
        if prim.GetPath().HasPrefix(_RENDER_ROOT):
            continue
        if DEPTH_API not in _api_items(prim):
            continue
        rel = prim.GetRelationship("camera")
        if rel and rel.GetTargets() == [camera.GetPath()]:
            out.append(prim)
    return out


def is_depth_camera(camera: Usd.Prim) -> bool:
    """True when ``camera`` is a Camera targeted by a depth RenderProduct.

    Rule from asset_converter#46: a RenderProduct outside ``/Render`` with
    ``OmniSensorDepthSensorSingleViewAPI`` whose ``camera`` relationship has
    exactly this Camera as its only target.
    """
    return (camera.GetTypeName() == "Camera"
            and bool(_depth_products(camera)))


def validate_depth_camera(camera: Usd.Prim) -> None:
    """Raise :class:`DepthCameraError` unless ``camera`` is a usable depth camera.

    On top of :func:`is_depth_camera` the RenderProduct must carry
    ``orderedVars`` naming existing ``RenderVar`` prims whose ``sourceName``
    equals their prim name (otherwise Isaac discards the product).
    """
    if camera.GetTypeName() != "Camera":
        raise DepthCameraError(f"{camera.GetPath()} is not a Camera")
    products = _depth_products(camera)
    if not products:
        raise DepthCameraError(
            f"no depth RenderProduct targets {camera.GetPath()}")
    stage = camera.GetStage()
    for prod in products:
        rel = prod.GetRelationship("orderedVars")
        targets = rel.GetTargets() if rel else []
        if not targets:
            raise DepthCameraError(
                f"{prod.GetPath()} has no orderedVars; Isaac would discard it")
        for t in targets:
            var = stage.GetPrimAtPath(t)
            if not var or var.GetTypeName() != "RenderVar":
                raise DepthCameraError(
                    f"{prod.GetPath()} orderedVars target {t} is not an "
                    "existing RenderVar")
            src = var.GetAttribute("sourceName")
            if not src or src.Get() != var.GetName():
                raise DepthCameraError(
                    f"{t} sourceName must equal its name {var.GetName()!r}")
