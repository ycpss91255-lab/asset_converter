import pytest
from pxr import Gf, Sdf, Usd, UsdGeom, Vt

from asset_converter.sensors.lidar import (
    LidarError,
    author_lidar_2d,
    lidar_elevation_count,
)

_P = "/World/base_link/lidar"


_KEEP = []


def _stage():
    stage = Usd.Stage.CreateInMemory()
    _KEEP.append(stage)  # prims expire with their stage
    UsdGeom.Xform.Define(stage, "/World")
    UsdGeom.Xform.Define(stage, "/World/base_link")
    return stage


def _author(stage, **kw):
    args = dict(samples=360, scan_rate_hz=10, min_angle_deg=0.0,
                max_angle_deg=360.0, range_min_m=0.1, range_max_m=30.0)
    args.update(kw)
    return author_lidar_2d(stage, _P, **args)


def _get(prim, name):
    return prim.GetAttribute(name).Get()


def test_type_and_api_schemas():
    stage = _stage()
    prim = _author(stage)
    assert prim.GetTypeName() == "OmniLidar"
    listop = prim.GetMetadata("apiSchemas")
    assert list(listop.explicitItems) == ["OmniSensorGenericLidarCoreAPI"]


def test_arrays_present_and_equal_length():
    prim = _author(_stage())
    names = ("azimuthDeg", "elevationDeg", "channelId", "fireTimeNs")
    arrays = [_get(prim, f"omni:sensor:Core:emitterState:s001:{n}") for n in names]
    assert all(a is not None for a in arrays)
    assert len({len(a) for a in arrays}) == 1


def test_firing_rate_formula():
    prim = _author(_stage(), samples=360, scan_rate_hz=10)
    assert _get(prim, "omni:sensor:Core:patternFiringRateHz") == 3600
    assert _get(prim, "omni:sensor:Core:scanRateBaseHz") == 10
    prim2 = _author(_stage(), samples=720, scan_rate_hz=20)
    assert _get(prim2, "omni:sensor:Core:patternFiringRateHz") == 14400


def test_exactly_one_elevation():
    prim = _author(_stage())
    assert set(_get(prim, "omni:sensor:Core:emitterState:s001:elevationDeg")) == {0.0}
    assert lidar_elevation_count(prim) == 1
    assert _get(prim, "omni:sensor:Core:numberOfEmitters") == 1


def test_minimal_attribute_set_and_types():
    prim = _author(_stage())
    t = {a.GetName(): str(a.GetTypeName()) for a in prim.GetAttributes()
         if a.GetName().startswith(("omni:", "emitterState"))}
    assert t["omni:sensor:Core:scanType"] == "token"
    assert _get(prim, "omni:sensor:Core:scanType") == "ROTARY"
    assert t["omni:sensor:Core:nearRangeM"] == "float"
    assert _get(prim, "omni:sensor:Core:nearRangeM") == pytest.approx(0.1)
    assert _get(prim, "omni:sensor:Core:farRangeM") == pytest.approx(30.0)
    assert t["omni:sensor:Core:accumulateOutputs"] == "bool"
    assert _get(prim, "omni:sensor:Core:accumulateOutputs") is True
    assert t["omni:sensor:Core:emitterState:s001:azimuthDeg"] == "float[]"
    assert t["omni:sensor:Core:emitterState:s001:channelId"] == "uint[]"
    assert t["omni:sensor:Core:emitterState:s001:fireTimeNs"] == "uint[]"
    assert t["omni:sensor:tickRate"] == "float"
    assert _get(prim, "omni:sensor:tickRate") == pytest.approx(10.0)


def test_attribute_value_types_are_sdf_types():
    # #116: types must match the Isaac schema / working reference prim.
    prim = _author(_stage())
    pre = "omni:sensor:Core:emitterState:s001:"
    assert prim.GetAttribute("omni:sensor:tickRate").GetTypeName() == \
        Sdf.ValueTypeNames.Float
    assert prim.GetAttribute(pre + "fireTimeNs").GetTypeName() == \
        Sdf.ValueTypeNames.UIntArray
    assert prim.GetAttribute(pre + "channelId").GetTypeName() == \
        Sdf.ValueTypeNames.UIntArray


def test_single_rotating_emitter():
    # Isaac rotary 2D (RPLIDAR style): one emitter, density from firing rate.
    prim = _author(_stage(), min_angle_deg=-180.0, max_angle_deg=180.0)
    pre = "omni:sensor:Core:emitterState:s001:"
    assert list(_get(prim, pre + "azimuthDeg")) == [0.0]  # #116
    assert list(_get(prim, pre + "fireTimeNs")) == [0]
    assert list(_get(prim, pre + "channelId")) == [1]  # #116: 1-based


# Reference grids and encoder ticks from the SOLID_STATE measurements in #108.
@pytest.mark.parametrize("lo,hi,samples,rate,ticks_per_deg,first_tick,tick_hz", [
    (-135, 135, 271, 10, 1, 0, 3600),
    (-45, 225, 811, 15, 3, 135, 16200),
], ids=["271-at-10Hz", "TiM781-811-at-15Hz"])
def test_partial_sweep_matches_measured_emitter_schedule(
        lo, hi, samples, rate, ticks_per_deg, first_tick, tick_hz):
    prim = _author(_stage(), min_angle_deg=lo, max_angle_deg=hi,
                   samples=samples, scan_rate_hz=rate)
    core = "omni:sensor:Core:"
    emitter = core + "emitterState:s001:"
    assert prim.GetTypeName() == "OmniLidar"
    assert lidar_elevation_count(prim) == 1
    assert _get(prim, core + "scanType") == "SOLID_STATE"
    assert _get(prim, core + "patternFiringRateHz") == rate
    assert _get(prim, core + "scanRateBaseHz") == rate
    assert _get(prim, core + "numberOfEmitters") == samples
    assert _get(prim, core + "numberOfChannels") == samples

    # Isaac Core azimuth has the opposite sign to link-frame azimuth (#108).
    assert list(_get(prim, emitter + "azimuthDeg")) == pytest.approx(
        [-lo - i / ticks_per_deg for i in range(samples)])
    assert list(_get(prim, emitter + "elevationDeg")) == [0.0] * samples
    assert list(_get(prim, emitter + "channelId")) == list(range(1, samples + 1))
    assert list(_get(prim, emitter + "fireTimeNs")) == [
        round((first_tick + i) * 1_000_000_000 / tick_hz) for i in range(samples)]


@pytest.mark.parametrize("lo,hi,samples,rate", [
    (-135, 135, 271, 10), (-45, 225, 811, 15),
], ids=["271-at-10Hz", "TiM781-811-at-15Hz"])
def test_partial_sweep_authors_measured_solid_state_attributes(lo, hi, samples, rate):
    common = dict(scan_rate_hz=rate, range_min_m=0.25, range_max_m=12.5,
                  translation=(1, 2, 3), rpy_deg=(0, 0, 90))
    rotary = _author(_stage(), **common)
    partial = _author(_stage(), min_angle_deg=lo, max_angle_deg=hi, samples=samples, **common)
    assert partial.GetMetadata("apiSchemas") == rotary.GetMetadata("apiSchemas")
    attrs = {a.GetName(): a.GetTypeName() for a in partial.GetAuthoredAttributes()}
    core = "omni:sensor:Core:"
    bank = core + "emitterState:s001:bank"
    rotary_types = {a.GetName(): a.GetTypeName() for a in rotary.GetAuthoredAttributes()}
    assert set(rotary_types) == _OFFICIAL_ATTRS
    measured_types = rotary_types | {
        core + "numLines": Sdf.ValueTypeNames.UInt,
        core + "numRaysPerLine": Sdf.ValueTypeNames.UIntArray,
        core + "maxReturns": Sdf.ValueTypeNames.UInt,
        bank: Sdf.ValueTypeNames.UIntArray,
    }
    # The 271-beam reference explicitly zeroes both angular errors.
    error_types = {core + field: Sdf.ValueTypeNames.Float
                   for field in ("azimuthErrorStd", "elevationErrorStd")}
    if samples == 271:
        assert attrs == measured_types | error_types
        for name in error_types:
            assert _get(partial, name) == 0.0
    else:
        assert measured_types.items() <= attrs.items()
        assert attrs.items() <= (measured_types | error_types).items()
    assert _get(partial, core + "numLines") == 1
    assert list(_get(partial, core + "numRaysPerLine")) == [samples]
    assert _get(partial, core + "maxReturns") == 1
    assert list(_get(partial, bank)) == [0] * samples
    assert _get(partial, "omni:sensor:tickRate") == rate
    for name in ("omni:sensor:Core:nearRangeM", "omni:sensor:Core:farRangeM",
                 "omni:sensor:Core:accumulateOutputs",
                 "xformOp:translate", "xformOp:rotateXYZ", "xformOpOrder"):
        assert _get(partial, name) == _get(rotary, name)


def test_pose_authored():
    stage = _stage()
    prim = author_lidar_2d(stage, _P, samples=8, scan_rate_hz=5,
                           min_angle_deg=0, max_angle_deg=360,
                           range_min_m=0.1, range_max_m=5,
                           translation=(1.0, 2.0, 3.0), rpy_deg=(0, 0, 90))
    m = UsdGeom.Xformable(prim).GetLocalTransformation()
    assert tuple(m.ExtractTranslation()) == pytest.approx((1.0, 2.0, 3.0))
    # rpy (0, 0, 90): local +X maps to world +Y (rotation about Z)
    x_axis = m.TransformDir(Gf.Vec3d(1, 0, 0))
    assert tuple(x_axis) == pytest.approx((0.0, 1.0, 0.0), abs=1e-6)


@pytest.mark.parametrize("kw", [
    {"samples": 0}, {"samples": -3}, {"samples": 1.5},
    {"scan_rate_hz": 0}, {"scan_rate_hz": -1}, {"scan_rate_hz": 2.5},
    {"min_angle_deg": 10.0, "max_angle_deg": 10.0},
    {"min_angle_deg": 90.0, "max_angle_deg": 0.0},
    {"min_angle_deg": 0.0, "max_angle_deg": 400.0},
    {"range_min_m": -0.1}, {"range_min_m": 5.0, "range_max_m": 5.0},
    {"range_min_m": 10.0, "range_max_m": 1.0},
    {"range_max_m": float("nan")},
])
def test_invalid_params_rejected(kw):
    with pytest.raises(LidarError):
        _author(_stage(), **kw)


def test_missing_parent_rejected():
    with pytest.raises(LidarError):
        author_lidar_2d(_stage(), "/Nope/lidar", samples=8, scan_rate_hz=5,
                        min_angle_deg=0, max_angle_deg=360,
                        range_min_m=0.1, range_max_m=5)


def test_checker_detects_missing_api_schema_or_arrays():
    stage = _stage()
    prim = _author(stage)
    prim.ClearMetadata("apiSchemas")
    with pytest.raises(LidarError):
        lidar_elevation_count(prim, require_api=True)
    prim2 = _author(_stage())
    prim2.RemoveProperty("omni:sensor:Core:emitterState:s001:channelId")
    with pytest.raises(LidarError):
        lidar_elevation_count(prim2, require_api=True)


def test_checker_rejects_unequal_array_lengths():
    prim = _author(_stage())
    prim.GetAttribute("omni:sensor:Core:emitterState:s001:azimuthDeg").Set(
        Vt.FloatArray([0.0, 1.0]))
    with pytest.raises(LidarError, match="differ in length"):
        lidar_elevation_count(prim)


def test_checker_requires_api_schema_by_default():
    prim = _author(_stage())
    prim.ClearMetadata("apiSchemas")
    with pytest.raises(LidarError, match="apiSchemas"):
        lidar_elevation_count(prim)
    # opting out still allows reading a prim without the schema
    assert lidar_elevation_count(prim, require_api=False) == 1


@pytest.mark.parametrize("lo,hi", [
    (-180.0, 180.0),
    (-3.14 * 57.29577951308232, 3.14 * 57.29577951308232),  # +-3.14 rad
    (0.0, 359.5),   # short by 0.5 deg < one 1-deg step
    (0.0, 360.5),   # over by 0.5 deg < one step
])
def test_near_full_span_within_one_step_is_a_full_turn(lo, hi):
    prim = _author(_stage(), samples=360, min_angle_deg=lo, max_angle_deg=hi)
    assert _get(prim, "omni:sensor:Core:patternFiringRateHz") == 3600
    assert list(_get(prim, "omni:sensor:Core:emitterState:s001:azimuthDeg")) == \
        [0.0]  # #116: full turn, start azimuth fixed to 0


def test_span_above_full_turn_tolerance_is_rejected_with_the_range():
    with pytest.raises(LidarError, match=r"361\.1"):
        _author(_stage(), samples=360, min_angle_deg=0.0, max_angle_deg=361.1)


def test_tolerance_scales_with_samples():
    # At 357 degrees, 120 samples put the span exactly one step short.
    for samples, scan_type in [(100, "ROTARY"), (120, "SOLID_STATE"),
                               (360, "SOLID_STATE")]:
        prim = _author(_stage(), samples=samples, min_angle_deg=0.0, max_angle_deg=357.0)
        assert _get(prim, "omni:sensor:Core:scanType") == scan_type


# #118: allow-list of attributes an OmniLidar prim may carry. Source: official
# schema omni.usd.schema.omni_sensors generatedSchema.usda as listed in the
# #46 comments (isaac round 1/2 + owner 2026-12-01 "official schema only"),
# #22 and #108; plus UsdGeom xform attributes. reportRateBaseHz is NOT in the
# schema (#118).
_OFFICIAL_ATTRS = {
    "omni:sensor:Core:scanType",
    "omni:sensor:Core:scanRateBaseHz",
    "omni:sensor:Core:patternFiringRateHz",
    "omni:sensor:Core:numberOfEmitters",
    "omni:sensor:Core:numberOfChannels",
    "omni:sensor:Core:nearRangeM",
    "omni:sensor:Core:farRangeM",
    "omni:sensor:Core:accumulateOutputs",
    "omni:sensor:Core:emitterState:s001:azimuthDeg",
    "omni:sensor:Core:emitterState:s001:elevationDeg",
    "omni:sensor:Core:emitterState:s001:channelId",
    "omni:sensor:Core:emitterState:s001:fireTimeNs",
    "omni:sensor:tickRate",
    "xformOp:translate",
    "xformOp:rotateXYZ",
    "xformOpOrder",
}


def test_118_only_official_schema_attributes():
    prim = _author(_stage())
    names = {a.GetName() for a in prim.GetAttributes()}
    assert names <= _OFFICIAL_ATTRS, sorted(names - _OFFICIAL_ATTRS)
    assert "omni:sensor:Core:reportRateBaseHz" not in names
