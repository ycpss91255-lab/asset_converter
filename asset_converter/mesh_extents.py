"""Read mesh bounding-box dimensions in the source frame, before URDF scaling."""

import struct
from pathlib import Path


def _msh_extents(path):
    import numpy as np

    # MuJoCo binary MSH starts with four counts, then packed XYZ vertices.
    # The compiled model recentres and rotates the mesh into its inertia frame.
    with path.open("rb") as stream:
        header = stream.read(16)
        if len(header) < 16:
            return None
        count, _, _, _ = struct.unpack("<4i", header)
        if not 0 < count <= (path.stat().st_size - 16) // 12:
            return None
        vertices = np.fromfile(stream, dtype="<f4", count=3 * count).reshape(-1, 3)
    return np.ptp(vertices.astype(float), axis=0)


def _dae_extents(path):
    import collada
    import numpy as np
    from collada.common import DaeError

    try:
        document = collada.Collada(str(path))
    except (DaeError, SyntaxError):
        return None
    if document.scene is None:
        groups = (geometry.primitives for geometry in document.geometries)
    else:
        # Bound primitives include the instance's scene transforms.
        groups = (geometry.primitives() for geometry in document.scene.objects("geometry"))
    bounds = []
    for primitives in groups:
        for primitive in primitives:
            vertices = primitive.vertex
            if len(vertices):
                bounds.append((vertices.min(axis=0), vertices.max(axis=0)))
    if not bounds:
        return None
    lower, upper = zip(*bounds)
    extents = np.max(upper, axis=0) - np.min(lower, axis=0)
    # Express the source up axis in the URDF's Z-up frame.
    if document.assetInfo.upaxis == "Y_UP":
        extents = extents[[0, 2, 1]]
    elif document.assetInfo.upaxis == "X_UP":
        extents = extents[[2, 1, 0]]
    return extents.astype(float) * (document.assetInfo.unitmeter or 1.0)


def mesh_extents(path: Path) -> tuple[float, ...] | None:
    """Return XYZ extents or None if no geometry can be measured."""
    try:
        extension = path.suffix.lower()
        if extension == ".msh":
            extents = _msh_extents(path)
        elif extension == ".dae":
            extents = _dae_extents(path)
        else:
            import trimesh

            scene = trimesh.load_scene(path, file_type=extension[1:], process=False,
                                       skip_materials=True)
            if not any(len(geometry.vertices) for geometry in scene.geometry.values()):
                return None
            extents = scene.extents
    except (ValueError, OSError, IndexError, KeyError, TypeError, AttributeError):
        # Preflight checks units. The target's importer diagnoses invalid geometry.
        return None
    return None if extents is None else tuple(map(float, extents))
