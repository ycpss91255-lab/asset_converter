"""Frozen, simulator-neutral scene layout in SI units."""

from dataclasses import dataclass, field

from asset_converter.ir.errors import IRError
from asset_converter.ir.model import Pose, _items, _name, _vec
from asset_converter.ir.units import check_number


def _pose(value):
    if not isinstance(value, Pose):
        raise IRError("pose", "must be a Pose")


@dataclass(frozen=True)
class SceneRobot:
    model: str
    pose: Pose = field(default_factory=Pose)

    def __post_init__(self):
        _name(self.model, "model")
        _pose(self.pose)


@dataclass(frozen=True)
class SceneObject:
    model: str
    pose: Pose = field(default_factory=Pose)
    name: str | None = None

    def __post_init__(self):
        _name(self.model, "model")
        _pose(self.pose)
        if self.name is not None:
            _name(self.name, "name")


@dataclass(frozen=True)
class ScenePhysics:
    gravity: tuple = (0.0, 0.0, -9.81)
    step_s: float = 0.002

    def __post_init__(self):
        object.__setattr__(self, "gravity", _vec(self.gravity, 3, "gravity"))
        step = check_number(self.step_s, "step_s")
        if step <= 0:
            raise IRError("step_s", "must be positive")
        object.__setattr__(self, "step_s", step)


@dataclass(frozen=True)
class SceneLight:
    name: str
    type: str
    color_rgb: tuple
    cast_shadows: bool
    pose: Pose = field(default_factory=Pose)
    outer_angle_rad: float | None = None

    def __post_init__(self):
        _name(self.name, "name")
        if self.type not in ("directional", "point", "spot"):
            raise IRError("type", "must be directional, point or spot")
        _pose(self.pose)
        rgb = _vec(self.color_rgb, 3, "color_rgb")
        if any(not 0 <= channel <= 1 for channel in rgb):
            raise IRError("color_rgb", "components must be in [0, 1]")
        object.__setattr__(self, "color_rgb", rgb)
        if not isinstance(self.cast_shadows, bool):
            raise IRError("cast_shadows", "must be a bool")
        if self.type == "spot":
            if self.outer_angle_rad is None:
                raise IRError("outer_angle_rad", "required for spot lights")
            angle = check_number(self.outer_angle_rad, "outer_angle_rad")
            if angle <= 0:
                raise IRError("outer_angle_rad", "must be positive")
            object.__setattr__(self, "outer_angle_rad", angle)
        elif self.outer_angle_rad is not None:
            raise IRError("outer_angle_rad", "only allowed for spot lights")


@dataclass(frozen=True)
class Scene:
    robot: SceneRobot
    ground: bool = False
    objects: tuple = ()
    physics: ScenePhysics = field(default_factory=ScenePhysics)
    lights: tuple = ()

    def __post_init__(self):
        if not isinstance(self.robot, SceneRobot):
            raise IRError("robot", "must be a SceneRobot")
        if not isinstance(self.ground, bool):
            raise IRError("ground", "must be a bool")
        object.__setattr__(self, "objects", _items(self.objects, SceneObject, "objects"))
        if not isinstance(self.physics, ScenePhysics):
            raise IRError("physics", "must be a ScenePhysics")
        object.__setattr__(self, "lights", _items(self.lights, SceneLight, "lights"))
