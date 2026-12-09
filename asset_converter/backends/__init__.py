"""Lazy simulator registry shared by model and scene conversion."""

from dataclasses import dataclass
from importlib import import_module
from pathlib import Path

from asset_converter.errors import ConvertError
from asset_converter.loss_report import REPORT_FILENAME
from asset_converter.publish import publish


@dataclass(frozen=True)
class Backend:
    name: str

    def prepare_output(self, urdf: Path, out: Path) -> None:
        """Check any format-specific output constraints before preflight."""
        if urdf == out / REPORT_FILENAME:
            raise ValueError(f"output would overwrite input URDF {urdf}")

    def write_model(self, model, stage, report):
        writer = import_module(f"{__name__}.{self.name}.model")
        return writer.write_model(model, stage, report)

    def publish_model(self, stage, out, product, report):
        publish(stage, out, report=report)

    def emit_scene(self, scene, output, packages=None):
        writer = import_module(f"{__name__}.{self.name}.scene")
        return writer.emit_scene(scene, output, packages)


class _MjcfBackend(Backend):
    def prepare_output(self, urdf, out):
        super().prepare_output(urdf, out)
        if urdf == out / (urdf.stem + ".xml"):
            raise ValueError(f"output would overwrite input URDF {urdf}")

    def publish_model(self, stage, out, product, report):
        from asset_converter.backends.mujoco.publish import publish_mjcf

        report.write_json(stage / REPORT_FILENAME)
        publish_mjcf(stage, out, product)


BACKENDS = {
    "isaac": Backend("isaac"),
    "gazebo": Backend("gazebo"),
    "mujoco": _MjcfBackend("mujoco"),
}


def get_backend(target: str) -> Backend:
    try:
        return BACKENDS[target]
    except KeyError:
        raise ConvertError(f"unknown conversion target: {target!r}") from None
