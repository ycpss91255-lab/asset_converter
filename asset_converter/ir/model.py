"""Robot IR: frozen dataclasses in SI units (m, kg, rad, s). No pxr import.

Drive gains are stored as SI physical intent (per rad); per-degree
conversion belongs to the exporter (see units.py). Drive and Sensor field
names follow the sim_asset config TOML (config/actuation.toml,
config/sensors.toml; sim_asset#100).
"""

import math
from dataclasses import dataclass, field
from types import MappingProxyType

from asset_converter.ir.errors import IRError
from asset_converter.ir.units import check_number

JOINT_TYPES = ("fixed", "revolute", "continuous", "prismatic", "floating", "planar")
DRIVE_MODES = ("velocity", "position", "effort", "passive")
SENSOR_TYPES = ("camera", "depth_camera", "2d_lidar", "3d_lidar", "imu")

# PSD checks absorb float rounding (e.g. a tensor computed from meshes that is
# singular by construction can come out a few ulps negative).
_PSD_RTOL = 1e-9


def _vec(value, n, name):
    try:
        items = tuple(value)
    except TypeError:
        raise IRError(name, f"must be a sequence of {n} numbers") from None
    if len(items) != n:
        raise IRError(name, f"must have {n} elements, got {len(items)}")
    return tuple(check_number(v, f"{name}[{i}]") for i, v in enumerate(items))


def _name(value, name):
    if not isinstance(value, str) or not value:
        raise IRError(name, "must be a non-empty string")
    return value


def _opt(value, name, nonneg=False):
    if value is None:
        return None
    value = check_number(value, name)
    if nonneg and value < 0:
        raise IRError(name, f"must be >= 0, got {value}")
    return value


def _set(obj, name, value):
    object.__setattr__(obj, name, value)


@dataclass(frozen=True)
class Pose:
    xyz: tuple = (0.0, 0.0, 0.0)
    rpy: tuple = (0.0, 0.0, 0.0)

    def __post_init__(self):
        _set(self, "xyz", _vec(self.xyz, 3, "xyz"))
        _set(self, "rpy", _vec(self.rpy, 3, "rpy"))


@dataclass(frozen=True)
class Inertial:
    mass: float
    inertia: tuple  # ixx, ixy, ixz, iyy, iyz, izz
    com: tuple = (0.0, 0.0, 0.0)
    rpy: tuple = (0.0, 0.0, 0.0)  # orientation of the inertia tensor frame

    def __post_init__(self):
        _set(self, "rpy", _vec(self.rpy, 3, "rpy"))
        mass = check_number(self.mass, "mass")
        if mass < 0:
            raise IRError("mass", f"must be >= 0, got {mass}")
        _set(self, "mass", mass)
        _set(self, "com", _vec(self.com, 3, "com"))
        ixx, ixy, ixz, iyy, iyz, izz = inertia = _vec(self.inertia, 6, "inertia")
        _set(self, "inertia", inertia)
        s = max(abs(ixx), abs(iyy), abs(izz))
        t1, t2, t3 = _PSD_RTOL * s, _PSD_RTOL * s**2, _PSD_RTOL * s**3
        det = (
            ixx * (iyy * izz - iyz * iyz)
            - ixy * (ixy * izz - iyz * ixz)
            + ixz * (ixy * iyz - iyy * ixz)
        )
        if (
            ixx < -t1 or iyy < -t1 or izz < -t1
            or ixx * iyy - ixy * ixy < -t2
            or ixx * izz - ixz * ixz < -t2
            or iyy * izz - iyz * iyz < -t2
            or det < -t3
        ):
            raise IRError("inertia", "must be positive semi-definite")


@dataclass(frozen=True)
class Material:
    name: str | None
    rgba: tuple | None = None
    texture: str | None = None

    def __post_init__(self):
        if self.rgba is not None:
            _set(self, "rgba", _vec(self.rgba, 4, "rgba"))


@dataclass(frozen=True)
class Geometry:
    kind: str
    filename: str | None = None
    scale: tuple = (1.0, 1.0, 1.0)
    size: tuple | None = None
    radius: float | None = None
    length: float | None = None

    def __post_init__(self):
        _set(self, "scale", _vec(self.scale, 3, "scale"))
        if self.size is not None:
            _set(self, "size", _vec(self.size, 3, "size"))
        _set(self, "radius", _opt(self.radius, "radius"))
        _set(self, "length", _opt(self.length, "length"))


@dataclass(frozen=True)
class Shape:
    """A visual or collision instance in the link frame."""

    name: str | None
    origin: Pose
    geometry: Geometry | None
    material: Material | None = None


@dataclass(frozen=True)
class Link:
    name: str
    inertial: Inertial = None
    visuals: tuple = ()
    collisions: tuple = ()

    def __post_init__(self):
        _name(self.name, "name")
        _set(self, "visuals", _items(self.visuals, Shape, "visuals"))
        _set(self, "collisions", _items(self.collisions, Shape, "collisions"))
        if self.inertial is not None and not isinstance(self.inertial, Inertial):
            raise IRError("inertial", "must be an Inertial")


@dataclass(frozen=True)
class JointLimit:
    lower: float = None
    upper: float = None
    effort: float = None  # N or N*m
    velocity: float = None  # m/s or rad/s

    def __post_init__(self):
        _set(self, "lower", _opt(self.lower, "lower"))
        _set(self, "upper", _opt(self.upper, "upper"))
        _set(self, "effort", _opt(self.effort, "effort", nonneg=True))
        _set(self, "velocity", _opt(self.velocity, "velocity", nonneg=True))
        if self.lower is not None and self.upper is not None and self.lower > self.upper:
            raise IRError("limit", f"lower {self.lower} > upper {self.upper}")


@dataclass(frozen=True)
class JointDynamics:
    damping: float | None = None
    friction: float | None = None

    def __post_init__(self):
        _set(self, "damping", _opt(self.damping, "damping"))
        _set(self, "friction", _opt(self.friction, "friction"))


@dataclass(frozen=True)
class Mimic:
    joint: str
    multiplier: float = 1.0
    offset: float = 0.0

    def __post_init__(self):
        _name(self.joint, "joint")
        _set(self, "multiplier", check_number(self.multiplier, "multiplier"))
        _set(self, "offset", check_number(self.offset, "offset"))


@dataclass(frozen=True)
class Joint:
    name: str
    type: str
    parent: str
    child: str
    origin: Pose = field(default_factory=Pose)
    axis: tuple = (1.0, 0.0, 0.0)
    limit: JointLimit = None
    dynamics: JointDynamics | None = None
    mimic: Mimic | None = None

    def __post_init__(self):
        _name(self.name, "name")
        if self.type not in JOINT_TYPES:
            raise IRError("type", f"must be one of {JOINT_TYPES}, got {self.type!r}")
        _name(self.parent, "parent")
        _name(self.child, "child")
        if self.parent == self.child:
            raise IRError("child", f"joint {self.name!r} connects {self.parent!r} to itself")
        if not isinstance(self.origin, Pose):
            raise IRError("origin", "must be a Pose")
        axis = _vec(self.axis, 3, "axis")
        norm = math.sqrt(sum(a * a for a in axis))
        if norm == 0:
            raise IRError("axis", "must be non-zero")
        _set(self, "axis", tuple(a / norm for a in axis))
        if self.limit is not None and not isinstance(self.limit, JointLimit):
            raise IRError("limit", "must be a JointLimit")
        if self.dynamics is not None and not isinstance(self.dynamics, JointDynamics):
            raise IRError("dynamics", "must be JointDynamics")
        if self.mimic is not None and not isinstance(self.mimic, Mimic):
            raise IRError("mimic", "must be a Mimic")


def _gain(value, name, positive):
    """Required gain: finite number, > 0 (or >= 0 when ``positive`` is False)."""
    value = check_number(value, name)  # rejects None, bool, nan, inf
    if positive and not value > 0:
        raise IRError(name, f"must be > 0, got {value}")
    if value < 0:
        raise IRError(name, f"must be >= 0, got {value}")
    return value


@dataclass(frozen=True)
class Drive:
    """Per-joint drive, as in sim_asset config/actuation.toml (SI, per rad).

    Rotational units; prismatic joints read them as the linear equivalent
    (N*m -> N, /rad -> /m). Limits and damping come from the URDF, and
    backend-specific values live in the free ``extras`` block. Isaac
    writes ``extras["armature_kgm2"]`` as ``physxJoint:armature`` in kg*m²
    for rotational joints and kg for prismatic joints.

    - velocity: ``kv_Nms_rad`` > 0 required; no kp / kd.
    - position: ``kp_Nm_rad`` > 0 and ``kd_Nms_rad`` >= 0 required; no kv.
    - effort, passive: no gains.
    """

    mode: str
    kv_Nms_rad: float = None  # N*m*s/rad or N*s/m
    kp_Nm_rad: float = None  # N*m/rad or N/m
    kd_Nms_rad: float = None  # N*m*s/rad or N*s/m
    # Extras carry source metadata; drive equality still describes mode and gains.
    extras: dict = field(default_factory=dict, compare=False, hash=False)

    def __post_init__(self):
        if self.mode not in DRIVE_MODES:
            raise IRError("mode", f"must be one of {DRIVE_MODES}, got {self.mode!r}")
        if not isinstance(self.extras, dict):
            raise IRError("extras", "must be a dict")
        _set(self, "extras", MappingProxyType(dict(self.extras)))
        required = {
            "velocity": {"kv_Nms_rad": True},
            "position": {"kp_Nm_rad": True, "kd_Nms_rad": False},
        }.get(self.mode, {})
        for name in ("kv_Nms_rad", "kp_Nm_rad", "kd_Nms_rad"):
            value = getattr(self, name)
            if name in required:
                _set(self, name, _gain(value, name, required[name]))
            elif value is not None:
                raise IRError(name, f"not allowed for mode {self.mode!r}")


@dataclass(frozen=True)
class Sensor:
    """Sensor mount, as in sim_asset config/sensors.toml.

    The common fields every type shares are typed fields. The pose is not
    stored: the URDF owns where ``link`` is. The per-type required fields
    (resolution, FOV, range, ... in SI) live in ``spec``, a read-only mapping
    filled and validated by the frontend (frontends/sensors.py); it is kept
    apart from ``extras``, the free block that is never checked, so a user
    key can never shadow a spec field.
    """

    name: str
    type: str
    link: str
    update_rate_hz: float
    extras: dict = field(default_factory=dict, hash=False)
    spec: dict = field(default_factory=dict, hash=False)

    def __post_init__(self):
        _name(self.name, "name")
        if self.type not in SENSOR_TYPES:
            raise IRError("type", f"must be one of {SENSOR_TYPES}, got {self.type!r}")
        _name(self.link, "link")
        rate = check_number(self.update_rate_hz, "update_rate_hz")
        if not rate > 0:
            raise IRError("update_rate_hz", f"must be > 0, got {rate}")
        _set(self, "update_rate_hz", rate)
        if not isinstance(self.extras, dict):
            raise IRError("extras", "must be a dict")
        _set(self, "extras", MappingProxyType(dict(self.extras)))
        if not isinstance(self.spec, dict):
            raise IRError("spec", "must be a dict")
        _set(self, "spec", MappingProxyType(dict(self.spec)))


@dataclass(frozen=True)
class Robot:
    name: str
    links: tuple
    joints: tuple = ()
    sensors: tuple = ()
    drives: dict = field(default_factory=dict, hash=False)  # joint name -> Drive

    def __post_init__(self):
        _name(self.name, "name")
        links = _items(self.links, Link, "links")
        joints = _items(self.joints, Joint, "joints")
        sensors = _items(self.sensors, Sensor, "sensors")
        if not links:
            raise IRError("links", "must not be empty")
        link_names = _unique([l.name for l in links], "links")
        joint_names = _unique([j.name for j in joints], "joints")
        _unique([s.name for s in sensors], "sensors")

        parent_of = {}
        for j in joints:
            for role, name in (("parent", j.parent), ("child", j.child)):
                if name not in link_names:
                    raise IRError("joints", f"joint {j.name!r} has unknown {role} link {name!r}")
            if j.child in parent_of:
                raise IRError("joints", f"link {j.child!r} has more than one parent joint")
            parent_of[j.child] = j.parent
        roots = [n for n in link_names if n not in parent_of]
        if len(roots) != 1:
            raise IRError("links", f"must form a tree with one root, found roots {roots}")
        for n in link_names:  # every link must reach the root (no cycles)
            seen = set()
            while n in parent_of:
                if n in seen:
                    raise IRError("joints", f"cycle through link {n!r}")
                seen.add(n)
                n = parent_of[n]

        for s in sensors:
            if s.link not in link_names:
                raise IRError("sensors", f"sensor {s.name!r} references unknown link {s.link!r}")
        by_name = {j.name: j for j in joints}
        drives = dict(self.drives)
        for jn, d in drives.items():
            if jn not in joint_names:
                raise IRError("drives", f"unknown joint {jn!r}")
            if by_name[jn].type == "fixed":
                raise IRError("drives", f"joint {jn!r} is fixed and cannot be driven")
            if not isinstance(d, Drive):
                raise IRError("drives", f"value for {jn!r} must be a Drive")

        _set(self, "links", links)
        _set(self, "joints", joints)
        _set(self, "sensors", sensors)
        _set(self, "drives", MappingProxyType(drives))
        object.__setattr__(self, "_root", roots[0])

    @property
    def root(self):
        return self._root


def _items(value, cls, name):
    items = tuple(value)
    for i, v in enumerate(items):
        if not isinstance(v, cls):
            raise IRError(f"{name}[{i}]", f"must be a {cls.__name__}")
    return items


def _unique(names, field_name):
    seen = set()
    for n in names:
        if n in seen:
            raise IRError(field_name, f"duplicate name {n!r}")
        seen.add(n)
    return seen
