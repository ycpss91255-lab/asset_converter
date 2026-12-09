"""Validate, stage and publish a model using its registered backend."""

from __future__ import annotations

import tempfile
from pathlib import Path
from typing import Mapping

from asset_converter.backends import get_backend
from asset_converter.errors import ConvertError
from asset_converter.loss_report import LossReport
from asset_converter.model_input import load_model, model_input


def convert_model(
    target: str,
    urdf_path: str | Path,
    out_dir: str | Path,
    packages: Mapping[str, str | Path] | None = None,
    contact: str | Path | None = None,
    actuation: str | Path | None = None,
    sensors: str | Path | None = None,
    *,
    sensor_root: str | Path | None = None,
    xacro_args: Mapping[str, str] | None = None,
    variants: str | Path | None = None,
    strict: bool = False,
    skip_unit_check: bool = False,
) -> Path:
    """Validate the inputs and publish the selected backend's staged model."""
    if variants is not None and target != "isaac":
        raise ConvertError("--variants requires --target isaac")
    out = Path(out_dir).resolve()
    with model_input(Path(urdf_path), packages, xacro_args) as (urdf, roots):
        backend = get_backend(target)
        backend.prepare_output(urdf, out)
        model = load_model(target, urdf, roots, contact, actuation, sensors,
                           sensor_root=sensor_root, skip_unit_check=skip_unit_check)
        out.parent.mkdir(parents=True, exist_ok=True)
        with tempfile.TemporaryDirectory(dir=out.parent) as tmp:
            stage = Path(tmp) / "model"
            stage.mkdir()
            report = LossReport(target, skip_unit_check=skip_unit_check)
            product = backend.write_model(model, stage, report)
            loss_count = report.emit()
            if strict and loss_count:
                raise ConvertError(f"strict conversion failed (reported losses: {loss_count})")
            if variants is not None:
                from asset_converter.color_variants import apply_color_variants
                apply_color_variants(stage / product, urdf, variants)
            backend.publish_model(stage, out, product, report)
    return out / product


def convert_mujoco_urdf(
    urdf_path: str | Path,
    out_dir: str | Path,
    packages: Mapping[str, str | Path] | None = None,
    contact: str | Path | None = None,
    actuation: str | Path | None = None,
    sensors: str | Path | None = None,
    *,
    strict: bool = False,
    xacro_args: Mapping[str, str] | None = None,
) -> Path:
    return convert_model(
        "mujoco", urdf_path, out_dir, packages, contact, actuation, sensors,
        strict=strict, xacro_args=xacro_args,
    )
