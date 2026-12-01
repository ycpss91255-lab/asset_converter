import pytest
from pxr import Sdf, Usd, UsdGeom

from asset_converter.sensors.lidar import (
    LidarError,
    author_lidar_3d,
    lidar_elevation_count,
)

_P = "/World/base_link/lidar3d"
_PRE = "omni:sensor:Core:emitterState:s001:"
_KEEP = []


def _stage():
    stage = Usd.Stage.CreateInMemory()
    _KEEP.append(stage)  # prims expire with their stage
    UsdGeom.Xform.Define(stage, "/World")
    UsdGeom.Xform.Define(stage, "/World/base_link")
    return stage


def _author(stage=None, **kw):
    args = dict(samples=1800, scan_rate_hz=10, channels=16,
                min_angle_deg=0.0, max_angle_deg=360.0,
                vertical_min_angle_deg=-15.0, vertical_max_angle_deg=15.0,
                range_min_m=0.1, range_max_m=100.0)
    args.update(kw)
    return author_lidar_3d(stage or _stage(), _P, **args)


def _get(prim, name):
    return prim.GetAttribute(name).Get()


def test_type_and_api_schemas():
    prim = _author()
    assert prim.GetTypeName() == "OmniLidar"
    assert list(prim.GetMetadata("apiSchemas").explicitItems) == [
        "OmniSensorGenericLidarCoreAPI"]


def test_emitter_arrays_equal_length_channels():
    prim = _author(channels=16)
    lengths = {len(_get(prim, _PRE + n)) for n in
               ("azimuthDeg", "elevationDeg", "channelId", "fireTimeNs")}
    assert lengths == {16}
    assert _get(prim, "omni:sensor:Core:numberOfEmitters") == 16
    assert _get(prim, "omni:sensor:Core:numberOfChannels") == 16


def test_elevation_count_equals_channels_and_spread():
    prim = _author(channels=16)
    elev = list(_get(prim, _PRE + "elevationDeg"))
    assert elev[0] == pytest.approx(-15.0)
    assert elev[-1] == pytest.approx(15.0)
    assert len(set(elev)) == 16
    assert lidar_elevation_count(prim, require_api=True) == 16
    assert lidar_elevation_count(_author(channels=2)) == 2


def test_firing_rate_formula():
    prim = _author(samples=1800, scan_rate_hz=10, channels=16)
    # #98: patternFiringRateHz is pattern fires per second (every emitter
    # fires each time), so points per channel per rev = rate / scanRate.
    assert _get(prim, "omni:sensor:Core:patternFiringRateHz") == 18000
    assert _get(prim, "omni:sensor:Core:scanRateBaseHz") == 10
    prim2 = _author(samples=360, scan_rate_hz=20, channels=4)
    assert _get(prim2, "omni:sensor:Core:patternFiringRateHz") == 7200


@pytest.mark.parametrize("channels", [2, 4, 16, 32])
def test_firing_rate_ratio_is_samples_for_any_channels(channels):
    # #98: patternFiringRateHz / scanRateBaseHz == samples, independent of
    # channels. The old formula (samples * channels * rate) fails this.
    prim = _author(samples=1800, scan_rate_hz=10, channels=channels)
    fire = _get(prim, "omni:sensor:Core:patternFiringRateHz")
    scan = _get(prim, "omni:sensor:Core:scanRateBaseHz")
    assert fire / scan == 1800


@pytest.mark.parametrize("channels", [2, 16])
def test_fire_time_ns_all_zero(channels):
    # #98: Isaac measurement - all emitters fire together (fireTimeNs == 0).
    prim = _author(channels=channels)
    assert list(_get(prim, _PRE + "fireTimeNs")) == [0] * channels


@pytest.mark.parametrize("channels", [2, 16])
def test_116_isaac_reference_attrs(channels):
    # #116/#50: channelId 1..N, azimuth 0, uint[] fireTimeNs, float tickRate,
    # accumulateOutputs true (measured working in Isaac).
    prim = _author(channels=channels, min_angle_deg=-180.0, max_angle_deg=180.0)
    assert list(_get(prim, _PRE + "channelId")) == list(range(1, channels + 1))
    assert list(_get(prim, _PRE + "azimuthDeg")) == [0.0] * channels
    assert prim.GetAttribute(_PRE + "fireTimeNs").GetTypeName() == \
        Sdf.ValueTypeNames.UIntArray
    assert prim.GetAttribute("omni:sensor:tickRate").GetTypeName() == \
        Sdf.ValueTypeNames.Float
    assert _get(prim, "omni:sensor:tickRate") == pytest.approx(10.0)
    assert _get(prim, "omni:sensor:Core:accumulateOutputs") is True


@pytest.mark.parametrize("kw", [
    {"channels": 1}, {"channels": 0}, {"channels": 2.5},
    {"samples": 0}, {"scan_rate_hz": 0},
    {"vertical_min_angle_deg": 15.0, "vertical_max_angle_deg": 15.0},
    {"vertical_min_angle_deg": 20.0, "vertical_max_angle_deg": -20.0},
    {"vertical_min_angle_deg": -91.0}, {"vertical_max_angle_deg": 91.0},
    {"vertical_max_angle_deg": float("nan")},
    {"min_angle_deg": 0.0, "max_angle_deg": 180.0},
    {"range_min_m": 5.0, "range_max_m": 5.0},
    {"range_min_m": -1.0},
])
def test_invalid_params_rejected(kw):
    with pytest.raises(LidarError):
        _author(**kw)


def test_missing_parent_rejected():
    with pytest.raises(LidarError):
        author_lidar_3d(_stage(), "/Nope/l", samples=8, scan_rate_hz=5,
                        channels=4, min_angle_deg=0, max_angle_deg=360,
                        vertical_min_angle_deg=-10, vertical_max_angle_deg=10,
                        range_min_m=0.1, range_max_m=5)


def test_checker_rejects_missing_api_or_arrays():
    prim = _author()
    prim.ClearMetadata("apiSchemas")
    with pytest.raises(LidarError):
        lidar_elevation_count(prim, require_api=True)
    prim2 = _author()
    prim2.RemoveProperty(_PRE + "elevationDeg")
    with pytest.raises(LidarError):
        lidar_elevation_count(prim2, require_api=True)


def test_near_full_span_within_one_step_is_a_full_turn():
    prim = _author(samples=360, min_angle_deg=-179.9, max_angle_deg=179.9)
    assert prim.GetAttribute("omni:sensor:Core:patternFiringRateHz").Get() == 3600


def test_span_off_by_more_than_one_step_is_rejected():
    with pytest.raises(LidarError, match=r"358\.8"):
        _author(samples=360, min_angle_deg=-179.9, max_angle_deg=178.9)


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
    prim = _author()
    names = {a.GetName() for a in prim.GetAttributes()}
    assert names <= _OFFICIAL_ATTRS, sorted(names - _OFFICIAL_ATTRS)
    assert "omni:sensor:Core:reportRateBaseHz" not in names
