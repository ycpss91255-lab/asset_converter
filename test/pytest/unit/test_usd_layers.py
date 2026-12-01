import pytest
from pxr import Sdf, Usd

from asset_converter.usd_layers import defining_target, edit_target_for_layer


class _Boom(Exception):
    pass


def _local_stage():
    stage = Usd.Stage.CreateInMemory()
    stage.DefinePrim("/r", "Xform")
    return stage


def _payload_stage():
    """Root layer payloads a sub layer that defines /r/j (like Payload/Physics)."""
    sub = Sdf.Layer.CreateAnonymous("sub.usda")
    sub_stage = Usd.Stage.Open(sub)
    sub_stage.DefinePrim("/r", "Xform")
    sub_stage.DefinePrim("/r/j", "Xform")
    root = Sdf.Layer.CreateAnonymous("root.usda")
    stage = Usd.Stage.Open(root)
    r = stage.DefinePrim("/r", "Xform")
    r.GetPayloads().AddPayload(sub.identifier, "/r")
    return stage, sub


def test_defining_layer_in_local_stack_gives_plain_target():
    stage = _local_stage()
    target = defining_target(stage.GetPrimAtPath("/r"), _Boom)
    assert target.GetLayer() == stage.GetRootLayer()


def test_defining_layer_in_payload_targets_that_layer():
    stage, sub = _payload_stage()
    prim = stage.GetPrimAtPath("/r/j")
    assert sub not in stage.GetLayerStack()
    target = defining_target(prim, _Boom)
    assert target.GetLayer() == sub
    with Usd.EditContext(stage, target):
        prim.SetCustomDataByKey("k", 1)
    assert sub.GetPrimAtPath("/r/j").customData["k"] == 1
    assert not stage.GetRootLayer().GetPrimAtPath("/r/j")


def test_no_defining_spec_raises_given_error():
    stage = _local_stage()
    over = stage.OverridePrim("/o")
    with pytest.raises(_Boom, match="/o: no defining spec"):
        defining_target(over, _Boom)


def test_edit_target_for_layer_unreachable_layer_raises_given_error():
    stage = _local_stage()
    stranger = Sdf.Layer.CreateAnonymous("x.usda")
    with pytest.raises(_Boom, match="cannot target layer"):
        edit_target_for_layer(stage.GetPrimAtPath("/r"), stranger, _Boom)
