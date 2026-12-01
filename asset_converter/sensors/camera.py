"""Isaac-native RGB camera prim authored with pure pxr (design: asset_converter#47).

Writes a standard ``UsdGeom.Camera`` under a link. Per isaac's measurements
(asset_converter#22) the standard attributes ``focalLength``,
``horizontalAperture``, ``verticalAperture`` and ``clippingRange`` are enough
to produce RGB and depth data; ``OmniSensorAPI`` is not needed and is not
written. A ``camera`` is told apart from a ``depth_camera`` by the *absence*
of a depth ``RenderProduct`` pointing at the prim (asset_converter#46), so
this module never authors one. ``depth_camera`` (#48) reuses
:func:`author_camera` and then adds its RenderProduct.

Unit convention: USD camera optics are in tenths of a scene unit and Isaac
treats them as millimetre-like numbers, so only the *ratio* matters for the
field of view. ``horizontalAperture`` defaults to 20.955 (the USD / Isaac
default) and ``focalLength`` is derived from the horizontal FOV. The vertical
aperture follows the image aspect ratio (square pixels). ``clippingRange`` is
in scene units (metres, the stage is metersPerUnit=1).

Orientation: a USD camera looks along -Z with +Y up, while sim_asset's sensor
frame follows SDF (looks along +X, +Z up). The default orientation rotates
the former onto the latter; pass ``orientation`` to override.
"""

from __future__ import annotations

import math
from typing import Sequence

from pxr import Gf, Sdf, Usd, UsdGeom

CAMERA_TYPE_NAME = "Camera"
DEFAULT_HORIZONTAL_APERTURE = 20.955


class CameraError(ValueError):
    """The camera prim cannot be authored as requested."""


def _sdf_forward_orientation() -> tuple[float, float, float, float]:
    """(w, x, y, z) taking USD camera -Z/+Y to link +X/+Z."""
    rot = Gf.Rotation(Gf.Vec3d.XAxis(), 90) * Gf.Rotation(Gf.Vec3d.ZAxis(), -90)
    q = rot.GetQuat()
    im = q.GetImaginary()
    return (q.GetReal(), im[0], im[1], im[2])


DEFAULT_ORIENTATION = _sdf_forward_orientation()


def _check_int(label: str, value) -> int:
    if isinstance(value, bool) or not isinstance(value, int) or value <= 0:
        raise CameraError(f"{label} must be a positive integer, got {value!r}")
    return value


def _check_float(label: str, value) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)) \
            or not math.isfinite(value):
        raise CameraError(f"{label} must be a finite number, got {value!r}")
    return float(value)


def camera_optics(
    width_px: int,
    height_px: int,
    horizontal_fov_rad: float,
    horizontal_aperture: float = DEFAULT_HORIZONTAL_APERTURE,
) -> tuple[float, float, float]:
    """Return ``(focal_length, horizontal_aperture, vertical_aperture)``.

    ``focal_length = h_aperture / (2 * tan(hfov / 2))`` and the vertical
    aperture scales with the aspect ratio. Raises :class:`CameraError` for a
    non-positive size or a FOV outside (0, pi).
    """
    w = _check_int("width_px", width_px)
    h = _check_int("height_px", height_px)
    fov = _check_float("horizontal_fov_rad", horizontal_fov_rad)
    if not 0.0 < fov < math.pi:
        raise CameraError(f"horizontal_fov_rad must be in (0, pi), got {fov}")
    ap = _check_float("horizontal_aperture", horizontal_aperture)
    if ap <= 0.0:
        raise CameraError(f"horizontal_aperture must be > 0, got {ap}")
    focal = ap / (2.0 * math.tan(fov / 2.0))
    return focal, ap, ap * h / w


def author_camera(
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
) -> Usd.Prim:
    """Define ``<link_path>/<name>`` as a standard ``UsdGeom.Camera``.

    ``translation`` is (x, y, z) and ``orientation`` a (w, x, y, z)
    quaternion, both in the link frame; ``orientation=None`` looks along the
    link's +X with +Z up. Pixel size only determines the aspect ratio here
    (a USD Camera has no resolution; that belongs to a RenderProduct).
    Raises :class:`CameraError` for invalid parameters, a missing link, an
    invalid name, or an already existing target prim; nothing is authored then.
    """
    focal, h_ap, v_ap = camera_optics(width_px, height_px, horizontal_fov_rad)
    near = _check_float("clip_near_m", clip_near_m)
    far = _check_float("clip_far_m", clip_far_m)
    if near <= 0.0 or far <= near:
        raise CameraError(
            f"clip range must satisfy 0 < near < far, got ({near}, {far})")

    link = stage.GetPrimAtPath(link_path)
    if not link:
        raise CameraError(f"camera '{name}': link prim {link_path} not found")
    if not Sdf.Path.IsValidIdentifier(name):
        raise CameraError(f"camera name '{name}' is not a valid prim name")
    path = link.GetPath().AppendChild(name)
    if stage.GetPrimAtPath(path):
        raise CameraError(f"camera '{name}': prim {path} already exists")

    cam = UsdGeom.Camera.Define(stage, path)
    cam.CreateProjectionAttr().Set(UsdGeom.Tokens.perspective)
    cam.CreateFocalLengthAttr().Set(focal)
    cam.CreateHorizontalApertureAttr().Set(h_ap)
    cam.CreateVerticalApertureAttr().Set(v_ap)
    cam.CreateClippingRangeAttr().Set(Gf.Vec2f(near, far))

    xf = UsdGeom.Xformable(cam)
    xf.AddTranslateOp().Set(Gf.Vec3d(*translation))
    w, x, y, z = DEFAULT_ORIENTATION if orientation is None else orientation
    xf.AddOrientOp().Set(Gf.Quatf(w, Gf.Vec3f(x, y, z)))
    return cam.GetPrim()
