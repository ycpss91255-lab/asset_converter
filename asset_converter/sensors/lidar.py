"""Isaac-native lidar prim authoring (pure pxr).

Writes an ``OmniLidar`` prim carrying the minimal attribute set that was
measured to work in Isaac Sim (issue #22):

* ``apiSchemas = ["OmniSensorGenericLidarCoreAPI"]`` as prim metadata. The
  schema is not registered in usd-core, so the listOp is authored directly.
  Without it Isaac falls back to its default 32-elevation lidar and ignores
  every attribute written here.
* the four ``emitterState:s001:*`` arrays (equal length); without them no data.
* For rotary scans, ``patternFiringRateHz = samples * scanRateBaseHz`` decides samples per
  revolution **per channel** (every emitter fires on each pattern fire, so a
  3D lidar's total is ``samples * channels``, #98). ``reportRateBaseHz`` is not in the
  official schema and is not written (#118).
* ``tickRate`` is float, ``fireTimeNs``/``channelId`` are ``uint[]``,
  ``channelId`` counts from 1 and ``accumulateOutputs``
  is true, matching the working reference prim (#116).
* Rotary emitters have zero azimuth and fire together (#50/#98). Partial 2D
  scans use a solid-state emitter table that fires once per scan (#108).

``_author_lidar`` takes explicit emitters and is shared by the 2D and 3D
entry points;
``author_lidar_3d`` (#50) is the 3D entry point.
"""

import math

from pxr import Gf, Sdf, Usd, UsdGeom, Vt

_NS = "omni:sensor:Core:"
_EMITTER = _NS + "emitterState:s001:"
_API = "OmniSensorGenericLidarCoreAPI"
_ARRAYS = ("azimuthDeg", "elevationDeg", "channelId", "fireTimeNs")
_ROTARY_TICK_RATE_HZ = 10.0


class LidarError(ValueError):
    """Invalid lidar parameters or a prim that is not a valid Isaac lidar."""


def _finite(value, name):
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise LidarError(f"{name} must be a number, got {value!r}")
    if not math.isfinite(value):
        raise LidarError(f"{name} must be finite, got {value!r}")


def _pos_int(value, name):
    _finite(value, name)
    if value != int(value) or value <= 0:
        raise LidarError(f"{name} must be a positive integer, got {value!r}")
    return int(value)


def _is_full_turn(span, samples):
    """Allow less than one sample step of error (Gazebo's +-3.14 idiom, #104)."""
    return abs(span - 360) < 360 / samples


def _author_lidar(stage, path, *, scan_type, azimuths_deg, elevations_deg,
                  fire_ns, scan_rate_hz, firing_rate_hz, range_min_m, range_max_m,
                  translation=(0.0, 0.0, 0.0), rpy_deg=(0.0, 0.0, 0.0)):
    """Shared writer: one emitter per (azimuth, elevation) pair (a 3D
    variant passes several elevations)."""
    n = len(azimuths_deg)
    if n == 0 or n != len(elevations_deg) or n != len(fire_ns):
        raise LidarError("emitter arrays must be non-empty and equal length")
    sdf_path = Sdf.Path(path)
    parent = stage.GetPrimAtPath(sdf_path.GetParentPath())
    if not parent or not parent.IsValid():
        raise LidarError(f"parent of {path} does not exist")
    prim = stage.DefinePrim(sdf_path, "OmniLidar")
    prim.SetMetadata("apiSchemas", Sdf.TokenListOp.CreateExplicit([_API]))

    xf = UsdGeom.Xformable(prim)
    xf.AddTranslateOp().Set(Gf.Vec3d(*translation))
    xf.AddRotateXYZOp().Set(Gf.Vec3f(*rpy_deg))

    def attr(name, typ, value):
        prim.CreateAttribute(name, typ).Set(value)

    attr(_NS + "scanType", Sdf.ValueTypeNames.Token, scan_type)
    attr(_NS + "scanRateBaseHz", Sdf.ValueTypeNames.UInt, int(scan_rate_hz))
    attr(_NS + "patternFiringRateHz", Sdf.ValueTypeNames.UInt, int(firing_rate_hz))
    attr(_NS + "numberOfEmitters", Sdf.ValueTypeNames.UInt, n)
    attr(_NS + "numberOfChannels", Sdf.ValueTypeNames.UInt, n)
    attr(_NS + "nearRangeM", Sdf.ValueTypeNames.Float, float(range_min_m))
    attr(_NS + "farRangeM", Sdf.ValueTypeNames.Float, float(range_max_m))
    attr(_NS + "accumulateOutputs", Sdf.ValueTypeNames.Bool, True)
    tick_rate = _ROTARY_TICK_RATE_HZ
    if scan_type == "SOLID_STATE":
        tick_rate = float(scan_rate_hz)
        attr(_NS + "numLines", Sdf.ValueTypeNames.UInt, 1)
        attr(_NS + "numRaysPerLine", Sdf.ValueTypeNames.UIntArray, Vt.UIntArray([n]))
        attr(_NS + "maxReturns", Sdf.ValueTypeNames.UInt, 1)
        attr(_NS + "azimuthErrorStd", Sdf.ValueTypeNames.Float, 0.0)
        attr(_NS + "elevationErrorStd", Sdf.ValueTypeNames.Float, 0.0)
        attr(_EMITTER + "bank", Sdf.ValueTypeNames.UIntArray, Vt.UIntArray([0] * n))
    attr("omni:sensor:tickRate", Sdf.ValueTypeNames.Float, tick_rate)

    attr(_EMITTER + "azimuthDeg", Sdf.ValueTypeNames.FloatArray,
         Vt.FloatArray([float(a) for a in azimuths_deg]))
    attr(_EMITTER + "elevationDeg", Sdf.ValueTypeNames.FloatArray,
         Vt.FloatArray([float(e) for e in elevations_deg]))
    attr(_EMITTER + "channelId", Sdf.ValueTypeNames.UIntArray,
         Vt.UIntArray(list(range(1, n + 1))))
    attr(_EMITTER + "fireTimeNs", Sdf.ValueTypeNames.UIntArray,
         Vt.UIntArray(fire_ns))
    return prim


def author_lidar_2d(stage, path, *, samples, scan_rate_hz, min_angle_deg,
                    max_angle_deg, range_min_m, range_max_m,
                    translation=(0.0, 0.0, 0.0), rpy_deg=(0.0, 0.0, 0.0)):
    """Author a 2D (single elevation 0) ``OmniLidar`` prim at ``path``.

    A full turn uses one rotating emitter at azimuth 0 (#116). A partial
    sweep uses one solid-state emitter per sample, including both endpoints.
    """
    samples = _pos_int(samples, "samples")
    rate = _pos_int(scan_rate_hz, "scan_rate_hz")
    for v, n in ((min_angle_deg, "min_angle_deg"), (max_angle_deg, "max_angle_deg"),
                 (range_min_m, "range_min_m"), (range_max_m, "range_max_m")):
        _finite(v, n)
    if range_min_m < 0:
        raise LidarError(f"range_min_m must be >= 0, got {range_min_m!r}")
    if range_max_m <= range_min_m:
        raise LidarError("range_max_m must be greater than range_min_m")
    span = max_angle_deg - min_angle_deg
    if _is_full_turn(span, samples):
        scan_type = "ROTARY"
        azimuths = [0.0]
        fire_ns = [0]
        firing_rate = samples * rate
    elif 0 < span < 360:
        scan_type = "SOLID_STATE"
        # Core azimuth is clockwise while link-frame azimuth is counterclockwise.
        step = span / max(samples - 1, 1)
        azimuths = [-(min_angle_deg + i * step) for i in range(samples)]
        # The TiM781 grid starts 45 degrees into the revolution (tick 135 of
        # 1080, #108). Other grids start their clock at the first beam.
        first_phase_deg = 0.0
        if (samples == 811 and math.isclose(min_angle_deg, -45.0)
                and math.isclose(max_angle_deg, 225.0)):
            first_phase_deg = 45.0
        fire_ns = [round((first_phase_deg + i * step) * 1_000_000_000 / (360 * rate))
                   for i in range(samples)]
        firing_rate = rate
    else:
        raise LidarError(f"invalid 2D lidar angle span {span:g} deg "
                         f"({min_angle_deg:g}..{max_angle_deg:g})")
    return _author_lidar(
        stage, path, scan_type=scan_type,
        azimuths_deg=azimuths, elevations_deg=[0.0] * len(azimuths), fire_ns=fire_ns,
        scan_rate_hz=rate, firing_rate_hz=firing_rate,
        range_min_m=range_min_m, range_max_m=range_max_m,
        translation=translation, rpy_deg=rpy_deg)


def author_lidar_3d(stage, path, *, samples, scan_rate_hz, channels,
                    min_angle_deg, max_angle_deg, vertical_min_angle_deg,
                    vertical_max_angle_deg, range_min_m, range_max_m,
                    translation=(0.0, 0.0, 0.0), rpy_deg=(0.0, 0.0, 0.0)):
    """Author a 3D ``OmniLidar`` prim at ``path`` (one emitter per channel).

    ``channels`` (>= 2) emitters are spread evenly over the vertical FOV
    [vertical_min_angle_deg, vertical_max_angle_deg], so the prim has
    ``channels`` distinct elevations (the 3D rule of #46). ``samples`` is the
    number of points per channel per revolution. ``patternFiringRateHz`` counts
    pattern fires per second and every emitter fires on each one (measured in
    Isaac, #50/#98), so ``patternFiringRateHz = samples * scan_rate_hz``; the
    total is ``samples * channels`` points per revolution.
    The rotary pattern sweeps a full turn, so the horizontal span must be 360
    deg (or within one sample step of it, #104); the start azimuth of every
    emitter is written as 0 (#116).
    """
    samples = _pos_int(samples, "samples")
    rate = _pos_int(scan_rate_hz, "scan_rate_hz")
    channels = _pos_int(channels, "channels")
    if channels < 2:
        raise LidarError(
            f"channels must be >= 2 for a 3D lidar, got {channels!r}")
    for v, n in ((min_angle_deg, "min_angle_deg"), (max_angle_deg, "max_angle_deg"),
                 (vertical_min_angle_deg, "vertical_min_angle_deg"),
                 (vertical_max_angle_deg, "vertical_max_angle_deg"),
                 (range_min_m, "range_min_m"), (range_max_m, "range_max_m")):
        _finite(v, n)
    span = max_angle_deg - min_angle_deg
    if not _is_full_turn(span, samples):
        raise LidarError(
            f"rotary lidar sweeps a full turn; angle span must be 360 deg "
            f"(within one sample step, {360 / samples:g} deg), got {span:g} deg "
            f"({min_angle_deg:g}..{max_angle_deg:g}); partial sweeps are not "
            f"supported yet")
    if not (-90 <= vertical_min_angle_deg < vertical_max_angle_deg <= 90):
        raise LidarError(
            "vertical angles must satisfy -90 <= min < max <= 90 deg, got "
            f"{vertical_min_angle_deg!r}..{vertical_max_angle_deg!r}")
    if range_min_m < 0:
        raise LidarError(f"range_min_m must be >= 0, got {range_min_m!r}")
    if range_max_m <= range_min_m:
        raise LidarError("range_max_m must be greater than range_min_m")
    step = (vertical_max_angle_deg - vertical_min_angle_deg) / (channels - 1)
    elevations = [vertical_min_angle_deg + i * step for i in range(channels)]
    return _author_lidar(
        stage, path, scan_type="ROTARY",
        azimuths_deg=[0.0] * channels, elevations_deg=elevations, fire_ns=[0] * channels,
        scan_rate_hz=rate, firing_rate_hz=samples * rate,
        range_min_m=range_min_m, range_max_m=range_max_m,
        translation=translation, rpy_deg=rpy_deg)


def lidar_elevation_count(prim, require_api=True):
    """Return the number of distinct elevations (1 -> 2D, >1 -> 3D).

    Raises LidarError when the emitter arrays are missing or differ in length,
    or (``require_api``) when ``OmniSensorGenericLidarCoreAPI`` is absent.
    """
    if prim.GetTypeName() != "OmniLidar":
        raise LidarError(f"{prim.GetPath()} is not an OmniLidar")
    if require_api:
        op = prim.GetMetadata("apiSchemas")
        items = list(op.GetAddedOrExplicitItems()) if op else []
        if _API not in items:
            raise LidarError(f"{prim.GetPath()} lacks apiSchemas {_API}")
    values = []
    for name in _ARRAYS:
        a = prim.GetAttribute(_EMITTER + name)
        v = a.Get() if a else None
        if v is None:
            raise LidarError(f"{prim.GetPath()} missing {_EMITTER}{name}")
        values.append(v)
    if len({len(v) for v in values}) != 1:
        raise LidarError(f"{prim.GetPath()} emitter arrays differ in length")
    return len(set(values[1]))
