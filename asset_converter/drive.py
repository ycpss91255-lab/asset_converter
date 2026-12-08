"""UsdPhysics.DriveAPI from URDF-derived values (design: asset_converter#21).

For every actuated joint in the converter output, apply ``DriveAPI``
(``angular`` for revolute/continuous, ``linear`` for prismatic):

* ``maxForce``  <- ``urdf:limit:effort`` (only if > 0)
* ``damping``   <- ``newton:damping`` (default 0)
* ``stiffness`` -> 0 (no position control is assumed without explicit input)

Units: probed against urdf-usd-converter 0.4.0, ``newton:damping`` is already
in USD units (per degree for angular joints, i.e. URDF damping * pi/180), so
the URDF-derived values are copied verbatim.

Skipped: fixed joints (incl. the synthetic ``root_joint``), joints of other
types, and mimic joints (``newton:mimicJoint``), which must follow their
leader rather than be driven independently.

Joints are identified by their URDF name: the converter sanitizes prim names
(``w-1`` -> ``tn__w1_h3``) and keeps the original in ``displayName``.
"""

from __future__ import annotations

import dataclasses
from dataclasses import dataclass
from pathlib import Path
from typing import Literal, Mapping

from pxr import Sdf, Tf, Usd, UsdPhysics

from asset_converter.ir.model import Drive
from asset_converter.ir.units import check_number, per_rad_to_per_deg, rad_to_deg
from asset_converter.usd_layers import defining_target

DAMPING_ATTR = "newton:damping"
EFFORT_ATTR = "urdf:limit:effort"
MIMIC_REL = "newton:mimicJoint"


class DriveError(ValueError):
    """Invalid drive input or output."""


@dataclass(frozen=True)
class DriveParams:
    drive_type: Literal["force", "acceleration"] = "force"
    stiffness: float = 0.0
    damping: float = 0.0
    max_force: float | None = None  # None -> not written (stays inf)


def urdf_joint_name(prim: Usd.Prim) -> str:
    return prim.GetDisplayName() or prim.GetName()


def drive_axis(prim: Usd.Prim) -> Literal["angular", "linear"] | None:
    """DriveAPI instance for a joint prim, or None if it gets no drive."""
    if prim.HasRelationship(MIMIC_REL):
        return None
    if prim.IsA(UsdPhysics.RevoluteJoint):
        return "angular"
    if prim.IsA(UsdPhysics.PrismaticJoint):
        return "linear"
    return None


def _validate(params: DriveParams, name: str) -> DriveParams:
    if params.drive_type not in ("force", "acceleration"):
        raise DriveError(f"{name}: bad drive type {params.drive_type!r}")
    for field in ("stiffness", "damping"):
        if getattr(params, field) < 0:
            raise DriveError(f"{name}: {field} must be >= 0")
    if params.max_force is not None and params.max_force < 0:
        raise DriveError(f"{name}: max_force must be >= 0")
    return params


def defaults_from_urdf_attrs(prim: Usd.Prim) -> DriveParams:
    damping = prim.GetAttribute(DAMPING_ATTR).Get()
    effort = prim.GetAttribute(EFFORT_ATTR).Get()
    if effort is not None and effort < 0:
        raise DriveError(f"{urdf_joint_name(prim)}: negative effort {effort}")
    return _validate(
        DriveParams(
            damping=float(damping) if damping is not None else 0.0,
            max_force=float(effort) if effort is not None and effort > 0 else None,
        ),
        urdf_joint_name(prim),
    )


def apply_drive(prim: Usd.Prim, params: DriveParams) -> None:
    """Write DriveAPI on one joint, into the layer that defines it. Idempotent."""
    axis = drive_axis(prim)
    if axis is None:
        raise DriveError(f"{urdf_joint_name(prim)}: joint gets no drive")
    _validate(params, urdf_joint_name(prim))
    with Usd.EditContext(prim.GetStage(), defining_target(prim, DriveError)):
        drive = UsdPhysics.DriveAPI.Apply(prim, axis)
        drive.CreateTypeAttr().Set(params.drive_type)
        drive.CreateStiffnessAttr().Set(params.stiffness)
        drive.CreateDampingAttr().Set(params.damping)
        if params.max_force is not None:
            drive.CreateMaxForceAttr().Set(params.max_force)


def params_from_ir(
    drive: Drive, axis: str, max_force: float | None
) -> DriveParams | None:
    """USD drive values for an IR Drive (asset_converter#53-#56), SI per rad in.

    Angular DriveAPI gains are per degree, so rad gains are scaled by pi/180;
    linear gains are per metre and copied as is. ``max_force`` (URDF effort
    limit) is passed through. ``passive`` gets no drive (None).

    * velocity: damping = kv, stiffness 0
    * position: stiffness = kp, damping = kd
    * effort: stiffness 0, damping 0 (direct force)
    """
    if drive.mode == "passive":
        return None

    def scale(value: float) -> float:
        return per_rad_to_per_deg(value) if axis == "angular" else value

    if drive.mode == "velocity":
        return DriveParams(damping=scale(drive.kv_Nms_rad), max_force=max_force)
    if drive.mode == "position":
        return DriveParams(
            stiffness=scale(drive.kp_Nm_rad),
            damping=scale(drive.kd_Nms_rad),
            max_force=max_force,
        )
    return DriveParams(max_force=max_force)


def _write_physx_joint_float(prim: Usd.Prim, attr: str, value: float) -> Sdf.Layer:
    target = defining_target(prim, DriveError)
    with Usd.EditContext(prim.GetStage(), target):
        # Author the schema token even when usd-core lacks PhysxSchema.
        prim.AddAppliedSchema("PhysxJointAPI")
        prim.CreateAttribute(attr, Sdf.ValueTypeNames.Float, custom=False).Set(value)
    return target.GetLayer()


def apply_drives(
    usd_path: str | Path,
    overrides: Mapping[str, DriveParams | Mapping[str, object]] | None = None,
    actuation: Mapping[str, Drive] | None = None,
) -> list[str]:
    """Apply drives to every actuated joint, save edited layers.

    ``overrides`` maps URDF joint names to a DriveParams or a dict of
    DriveParams fields, which win over URDF-derived values. Returns the URDF
    names of the driven joints.

    ``actuation`` ({URDF joint: IR Drive}, from config/actuation.toml) replaces
    the URDF-derived defaults: listed joints get their mode's drive, every
    other actuated joint is passive (no DriveAPI). Not combinable with
    ``overrides``. With ``actuation=None`` the URDF defaults (#21) apply.
    A configured armature is joint inertia and applies even in passive mode.
    """
    if actuation is not None and overrides:
        raise DriveError("overrides and actuation cannot be combined")
    try:
        stage = Usd.Stage.Open(str(usd_path))
    except Tf.ErrorException as e:
        raise DriveError(f"cannot open USD {usd_path}") from e
    joints = {}
    for prim in stage.Traverse():
        if drive_axis(prim) is not None:
            joints[urdf_joint_name(prim)] = prim
    overrides = dict(overrides or {})
    for name in overrides:
        if name not in joints:
            raise DriveError(f"override for unknown or non-actuated joint: {name}")
    if actuation is not None:
        bad = sorted(set(actuation) - set(joints))
        if bad:
            raise DriveError(
                f"actuation for unknown, fixed or mimic joint(s): {bad}"
            )

    fields = {f.name for f in dataclasses.fields(DriveParams)}
    layers = set()
    driven = []
    for name, prim in joints.items():
        params = defaults_from_urdf_attrs(prim)
        if actuation is not None:
            drive = actuation.get(name, Drive("passive"))
            if "armature_kgm2" in drive.extras:
                value = check_number(drive.extras["armature_kgm2"], f"{name}.armature_kgm2")
                layers.add(_write_physx_joint_float(prim, "physxJoint:armature", value))
            axis = drive_axis(prim)
            params = params_from_ir(drive, axis, params.max_force)
            if params is None:
                continue
            # Omit maxJointVelocity when TOML has no limit. URDF velocity is not a fallback.
            key = "velocity_limit_rad_s" if axis == "angular" else "velocity_limit_m_s"
            if key in drive.extras:
                limit = check_number(drive.extras[key], f"{name}.{key}")
                if limit < 0:
                    raise DriveError(f"{name}.{key}: must be >= 0")
                velocity = rad_to_deg(limit) if axis == "angular" else limit
                layers.add(_write_physx_joint_float(prim, "physxJoint:maxJointVelocity", velocity))
        ov = overrides.get(name)
        if isinstance(ov, DriveParams):
            params = ov
        elif ov:
            bad = set(ov) - fields
            if bad:
                raise DriveError(f"{name}: unknown override field(s) {sorted(bad)}")
            params = dataclasses.replace(params, **ov)
        apply_drive(prim, params)
        driven.append(name)
        layers.update(s.layer for s in prim.GetPrimStack())
    for layer in layers:
        if layer.dirty:
            layer.Save()
    return driven
