"""Check an output USD's drives against ``config/actuation.toml`` (asset_converter#77).

Pure pxr, no simulator. The expected USD values are derived here from the
documented rules, independently of the writer (``drive.py``):

* velocity: stiffness 0, damping = kv
* position: stiffness = kp, damping = kd
* effort:   stiffness 0, damping 0 (direct force)
* passive, unlisted, fixed and mimic joints: no DriveAPI at all

Angular joints (revolute) take gains per degree, i.e. the SI per-rad value
times pi/180; linear joints (prismatic) take them per metre unchanged. The
drive type is ``force`` and the instance is ``angular`` / ``linear``.
``maxForce`` comes from the URDF effort limit and is not part of actuation.toml,
so it is not checked here.

Every mismatch is reported, naming the URDF joint and the USD field.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from pathlib import Path

from pxr import Tf, Usd, UsdPhysics

from asset_converter.frontends.actuation import load_actuation

_REL_TOL = 1e-6
_ABS_TOL = 1e-9
_DRIVE_PREFIX = "PhysicsDriveAPI:"


class DriveCheckError(ValueError):
    """The USD cannot be read."""


@dataclass(frozen=True)
class Mismatch:
    joint: str
    field: str
    expected: object
    actual: object

    def __str__(self) -> str:
        return (
            f"{self.joint}: {self.field}: expected {self.expected!r}, "
            f"got {self.actual!r}"
        )


def _name(prim: Usd.Prim) -> str:
    # the converter sanitizes prim names and keeps the URDF name as displayName
    return prim.GetDisplayName() or prim.GetName()


def _axis(prim: Usd.Prim) -> str | None:
    if prim.IsA(UsdPhysics.RevoluteJoint):
        return "angular"
    if prim.IsA(UsdPhysics.PrismaticJoint):
        return "linear"
    return None


def _expected(drive) -> tuple[float, float] | None:
    """(stiffness, damping) per rad / per metre for an IR Drive, None = no drive."""
    if drive.mode == "passive":
        return None
    if drive.mode == "velocity":
        return 0.0, drive.kv_Nms_rad
    if drive.mode == "position":
        return drive.kp_Nm_rad, drive.kd_Nms_rad
    return 0.0, 0.0


def _close(a, b) -> bool:
    return a is not None and math.isclose(a, b, rel_tol=_REL_TOL, abs_tol=_ABS_TOL)


def check_drives(usd_path: str | Path, actuation: str | Path) -> list[Mismatch]:
    """Mismatches between the USD's drives and actuation.toml (empty = ok)."""
    drives = load_actuation(actuation)
    try:
        stage = Usd.Stage.Open(str(usd_path))
    except Tf.ErrorException as e:
        raise DriveCheckError(f"cannot open USD {usd_path}") from e

    out: list[Mismatch] = []
    seen = set()
    for prim in stage.Traverse():
        axis = _axis(prim)
        is_joint = prim.IsA(UsdPhysics.Joint)
        if not is_joint:
            continue
        name = _name(prim)
        seen.add(name)
        applied = {
            s[len(_DRIVE_PREFIX):]
            for s in prim.GetAppliedSchemas()
            if s.startswith(_DRIVE_PREFIX)
        }
        driven = axis is not None and not prim.HasRelationship("newton:mimicJoint")
        want = _expected(drives[name]) if driven and name in drives else None

        if want is None:
            for inst in sorted(applied):
                out.append(Mismatch(name, "DriveAPI", "none", inst))
            continue

        for inst in sorted(applied - {axis}):
            out.append(Mismatch(name, "DriveAPI", axis, inst))
        if axis not in applied:
            out.append(Mismatch(name, "DriveAPI", axis, "none"))
            continue
        scale = math.pi / 180.0 if axis == "angular" else 1.0
        api = UsdPhysics.DriveAPI(prim, axis)
        dtype = api.GetTypeAttr().Get()
        if dtype != "force":
            out.append(Mismatch(name, "type", "force", dtype))
        for field, attr, value in (
            ("stiffness", api.GetStiffnessAttr(), want[0] * scale),
            ("damping", api.GetDampingAttr(), want[1] * scale),
        ):
            actual = attr.Get()
            if not _close(actual, value):
                out.append(Mismatch(name, field, value, actual))

    for name in sorted(set(drives) - seen):
        out.append(Mismatch(name, "joint", "present in USD", "missing"))
    return out
