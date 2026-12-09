"""Load schema 1 scene TOML into the simulator-neutral scene IR."""

import tomllib
from pathlib import Path
from typing import Mapping

from asset_converter.ir.errors import IRError
from asset_converter.ir.model import Pose
from asset_converter.ir.scene import Scene, SceneLight, SceneObject, ScenePhysics, SceneRobot
from asset_converter.preflight import resolve_mesh_uri


def _table(value, path, required=(), optional=()):
    if not isinstance(value, dict):
        raise IRError(path, "must be a table")
    prefix = f"{path}." if path else ""
    for key in value:
        if key not in required and key not in optional:
            raise IRError(prefix + key, "unknown key")
    for key in required:
        if key not in value:
            raise IRError(prefix + key, "missing required field")
    return value.copy()


def _entries(data, key):
    entries = data.get(key, [])
    if not isinstance(entries, list):
        raise IRError(key, f"must be an array of tables ([[{key}]])")
    for index, entry in enumerate(entries):
        yield f"{key}[{index}]", entry


def _build(cls, path, **fields):
    try:
        return cls(**fields)
    except IRError as exc:
        raise IRError(f"{path}.{exc.field}", exc.message) from exc


def _pose(entry, path):
    path = f"{path}.pose"
    fields = _table(entry.get("pose", {}), path, optional=("xyz", "rpy"))
    return _build(Pose, path, **fields)


def _model_entry(cls, entry, path, mount, packages):
    required = ("model", "name") if cls is SceneObject else ("model",)
    fields = _table(entry, path, required=required, optional=("pose",))
    model = fields["model"]
    field = f"{path}.model"
    if not isinstance(model, str) or not model:
        raise IRError(field, "must be a non-empty string")
    if Path(model).is_absolute() or ("://" in model and not model.startswith("package://")):
        raise IRError(field, "expected a mount-relative path or package:// URI")
    try:
        resolved, problem = resolve_mesh_uri(model, mount, packages)
        if problem:
            raise ValueError(problem)
        if not resolved.is_file():
            raise ValueError(f"model file does not exist: {resolved}")
    except (OSError, ValueError) as exc:
        raise IRError(field, str(exc)) from exc
    fields["model"] = str(resolved)
    fields["pose"] = _pose(fields, path)
    return _build(cls, path, **fields)


def _light(entry, path):
    fields = _table(entry, path, required=("name", "type", "color_rgb", "cast_shadows"),
                    optional=("pose", "outer_angle_rad"))
    fields["pose"] = _pose(fields, path)
    return _build(SceneLight, path, **fields)


def load_scene(path: str | Path, packages: Mapping[str, str | Path] | None = None) -> Scene:
    """Resolve models from the sim_asset package root or the working directory."""
    path = Path(path)
    try:
        with path.open("rb") as source:
            data = tomllib.load(source)
    except (tomllib.TOMLDecodeError, UnicodeDecodeError) as exc:
        raise ValueError(f"{path}: invalid TOML: {exc}") from exc

    _table(data, "", required=("schema", "robot"),
           optional=("physics", "environment", "objects", "light"))
    if type(data["schema"]) is not int or data["schema"] != 1:
        raise IRError("schema", "must be the integer 1")
    physics = _table(data.get("physics", {}), "physics", optional=("gravity", "step_s"))
    environment = _table(data.get("environment", {}), "environment", optional=("ground",))
    ground = environment.get("ground", False)
    if not isinstance(ground, bool):
        raise IRError("environment.ground", "must be a bool")

    # Relative --package roots use the input file's directory, as for model conversion.
    base = path.absolute().parent
    roots = {name: base / root for name, root in (packages or {}).items()}
    mount = roots.get("sim_asset", Path.cwd())
    scene = Scene(
        physics=_build(ScenePhysics, "physics", **physics),
        ground=ground,
        robot=_model_entry(SceneRobot, data["robot"], "robot", mount, roots),
        objects=tuple(_model_entry(SceneObject, entry, key, mount, roots)
                      for key, entry in _entries(data, "objects")),
        lights=tuple(_light(entry, key) for key, entry in _entries(data, "light")),
    )
    names = set()
    for key, entries in (("objects", scene.objects), ("light", scene.lights)):
        for index, entry in enumerate(entries):
            if entry.name in names:
                raise IRError(f"{key}[{index}].name", f"duplicate scene name {entry.name!r}")
            names.add(entry.name)
    return scene
