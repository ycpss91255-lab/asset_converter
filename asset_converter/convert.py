"""Public model conversion API."""

from __future__ import annotations

from pathlib import Path
from typing import Mapping

from asset_converter.errors import ConvertError
from asset_converter.model import convert_model
from asset_converter.validation import check_joint_values


def convert_urdf(
    urdf_path: str | Path,
    out_dir: str | Path,
    packages: Mapping[str, str | Path] | None = None,
    contact: str | Path | None = None,
    actuation: str | Path | None = None,
    sensors: str | Path | None = None,
    *,
    xacro_args: Mapping[str, str] | None = None,
    variants: str | Path | None = None,
    strict: bool = False,
) -> Path:
    """Convert a URDF or xacro model and return the root usda path.

    ``contact`` is an optional config/contact.toml; every link with a
    collision gets a friction material (1.0 unless the file says otherwise).

    ``actuation`` is an optional config/actuation.toml: listed joints get the
    drive of their mode, every other non-fixed joint is passive (no DriveAPI).
    Without it the URDF-derived drives (#21) are kept.

    ``sensors`` is an optional config/sensors.toml; its sensors are authored
    under their links (SensorsError, before any output, if the file is bad).

    ``variants`` is an optional color variant TOML for the Isaac root USD.

    With ``strict=True``, any reported conversion loss raises ConvertError
    before the staged output is published.

    Any failure leaves ``out_dir`` as it was: the work happens in a staging
    dir that is published only when every step succeeded. Files already in
    ``out_dir`` are never deleted (same-named ones are overwritten on success).
    """
    return convert_model(
        "isaac", urdf_path, out_dir, packages, contact, actuation, sensors,
        variants=variants, strict=strict, xacro_args=xacro_args,
    )
