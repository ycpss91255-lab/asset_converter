"""Edit targets for layers that are not in a stage's local layer stack.

Converter output keeps joints, sensors and materials in payload layers
(e.g. Payload/Physics.usda). Those layers are not in the stage's local layer
stack, so an edit target for them has to be built from the prim index node
that contributes the layer.
"""

from __future__ import annotations

from pxr import Sdf, Usd


def edit_target_for_layer(
    prim: Usd.Prim, layer: Sdf.Layer, error: type[Exception]
) -> Usd.EditTarget:
    """Edit target that writes ``prim`` opinions into ``layer``.

    Raises ``error`` when no prim index node contributes the layer.
    """
    stage = prim.GetStage()
    if layer in stage.GetLayerStack():
        return Usd.EditTarget(layer)
    for node in prim.GetPrimIndex().rootNode.children:
        if layer in node.layerStack.layers:
            return Usd.EditTarget(layer, node)
    raise error(f"{prim.GetPath()}: cannot target layer {layer.identifier}")


def defining_target(prim: Usd.Prim, error: type[Exception]) -> Usd.EditTarget:
    """Edit target for the layer holding the prim's defining (def) spec.

    Raises ``error`` when the prim has no defining spec or the layer cannot
    be targeted.
    """
    for spec in prim.GetPrimStack():
        if spec.specifier == Sdf.SpecifierDef:
            return edit_target_for_layer(prim, spec.layer, error)
    raise error(f"{prim.GetPath()}: no defining spec")
