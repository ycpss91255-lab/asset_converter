"""Isaac-native IMU prim authored with pure pxr (design: asset_converter#51).

Writes an ``IsaacImuSensor`` prim under a link. Findings from isaac's
measurements (asset_converter#22): no ``apiSchemas`` is needed; Isaac's own
prims carry ``enabled`` and three ``*FilterWidth`` attributes (= 1), which are
written the same way here. The link, or one of its ancestors, must carry
``RigidBodyAPI``; otherwise Isaac silently never produces data
(``is_valid=False``), so this module raises instead.
"""

from __future__ import annotations

import math
from typing import Sequence

from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics

IMU_TYPE_NAME = "IsaacImuSensor"

_FILTER_WIDTH_ATTRS = (
    "linearAccelerationFilterWidth",
    "angularVelocityFilterWidth",
    "orientationFilterWidth",
)


class ImuError(ValueError):
    """The IMU prim cannot be authored as requested."""


def _has_rigid_body(prim: Usd.Prim) -> bool:
    while prim and not prim.IsPseudoRoot():
        if prim.HasAPI(UsdPhysics.RigidBodyAPI):
            return True
        prim = prim.GetParent()
    return False


def _unit_quaternion(name: str, q: Sequence[float]) -> tuple[float, ...]:
    """Return ``q`` (w, x, y, z) normalized; reject zero or malformed input."""
    if len(q) != 4 or not all(math.isfinite(v) for v in q):
        raise ImuError(f"IMU '{name}': quaternion must be 4 finite numbers, got {tuple(q)}")
    norm = math.sqrt(sum(v * v for v in q))
    if norm == 0.0:
        raise ImuError(f"IMU '{name}': zero quaternion is not a valid orientation")
    return tuple(v / norm for v in q)


def author_imu(
    stage: Usd.Stage,
    link_path: str | Sdf.Path,
    name: str,
    translation: Sequence[float] = (0.0, 0.0, 0.0),
    orientation: Sequence[float] = (1.0, 0.0, 0.0, 0.0),
) -> Usd.Prim:
    """Define ``<link_path>/<name>`` as an ``IsaacImuSensor``.

    ``translation`` is (x, y, z) and ``orientation`` a (w, x, y, z)
    quaternion, both in the link frame; a non-unit quaternion is normalized,
    a zero or non-finite one raises. Raises :class:`ImuError` if the name is
    not a valid prim name (checked first), the link is missing, neither the
    link nor an ancestor has ``RigidBodyAPI``, or the target prim already
    exists.
    """
    if not Sdf.Path.IsValidIdentifier(name):
        raise ImuError(f"IMU name '{name}' is not a valid prim name")
    w, x, y, z = _unit_quaternion(name, orientation)
    link = stage.GetPrimAtPath(link_path)
    if not link:
        raise ImuError(f"IMU '{name}': link prim {link_path} not found")
    if not _has_rigid_body(link):
        raise ImuError(
            f"IMU '{name}': neither {link_path} nor its ancestors have "
            "RigidBodyAPI; Isaac would never produce data"
        )
    path = link.GetPath().AppendChild(name)
    if stage.GetPrimAtPath(path):
        raise ImuError(f"IMU '{name}': prim {path} already exists")

    prim = stage.DefinePrim(path, IMU_TYPE_NAME)
    prim.CreateAttribute("enabled", Sdf.ValueTypeNames.Bool).Set(True)
    for attr in _FILTER_WIDTH_ATTRS:
        prim.CreateAttribute(attr, Sdf.ValueTypeNames.Int).Set(1)

    xf = UsdGeom.Xformable(prim)
    xf.AddTranslateOp().Set(Gf.Vec3d(*translation))
    xf.AddOrientOp().Set(Gf.Quatf(w, Gf.Vec3f(x, y, z)))
    return prim
