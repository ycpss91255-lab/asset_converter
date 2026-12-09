"""Report backend limitations against the original, per-link URDF collisions."""

from functools import cache
from pathlib import Path

from asset_converter.errors import ConvertError
from asset_converter.ir.collision import Approximation
from asset_converter.preflight import resolve_mesh_uri


def _is_convex(path: Path) -> bool:
    import trimesh

    if path.suffix.lower() == ".msh":
        # MSH here is MuJoCo's binary format. Let its native importer decode
        # the original triangles, including faces inside the cooked hull.
        import mujoco

        spec = mujoco.MjSpec()
        spec.add_mesh(name="part", file=str(path))
        spec.worldbody.add_geom(type=mujoco.mjtGeom.mjGEOM_MESH, meshname="part")
        model = spec.compile()
        mesh = trimesh.Trimesh(vertices=model.mesh_vert, faces=model.mesh_face)
    else:
        # Bake scene transforms before testing the whole collision. Separate
        # convex objects inside one file still become a single MuJoCo hull.
        mesh = trimesh.load_scene(path, skip_materials=True).to_geometry()
    if not isinstance(mesh, trimesh.Trimesh):
        return False
    # Normals and UV seams can duplicate vertices of the same solid in OBJ.
    mesh.merge_vertices(merge_tex=True, merge_norm=True)
    if not mesh.is_watertight or mesh.body_count != 1:
        return False
    if not mesh.is_winding_consistent or mesh.volume < 0:
        mesh.fix_normals()
    return bool(mesh.is_convex)


def report_collision_losses(collisions, report, urdf_dir, packages):
    @cache
    def convex(uri):
        path, problem = resolve_mesh_uri(uri, urdf_dir, packages or {})
        if problem:
            raise ConvertError(problem)
        try:
            return _is_convex(path)
        except (ValueError, OSError, RuntimeError, IndexError, KeyError):
            # A target can accept a mesh that the inspection library cannot
            # decode. Keep that distinction visible in the loss diagnostic.
            return None

    rejected = []
    for shapes in collisions.values():
        meshes = [c for c in shapes if c.mesh]
        if report.target == "mujoco":
            requested = [c for c in meshes if c.approximation != Approximation.HULL]
            if not requested or (len(shapes) > 1 and all(convex(c.mesh) is True for c in meshes)):
                continue
            for c in requested:
                reason = "MJCF uses each mesh's convex hull. Supply multiple convex URDF collisions"
                report.register(kind="collision", name=c.label, field="approximation",
                                value=c.approximation, status="unsupported", reason=reason)
                rejected.append(f"{c.label}={c.approximation}")
        elif report.target == "isaac":
            for c in meshes:
                if c.approximation == Approximation.HULL and convex(c.mesh) is False:
                    report.register(kind="collision", name=c.label, field="approximation",
                                    value=c.approximation, status="approximated",
                                    reason="the convex hull fills concavities in the collision mesh")
        else:
            for c in meshes:
                if c.approximation == Approximation.HULL:
                    convexity = convex(c.mesh)
                    if convexity is True:
                        continue
                    reason = "Gazebo's default DART engine retains concave mesh geometry"
                    if convexity is None:
                        reason += " (could not verify convexity of the source mesh)"
                else:
                    reason = "mesh collision behavior is determined by the Gazebo physics engine"
                report.register(kind="collision", name=c.label, field="approximation",
                                value=c.approximation, status="unsupported", reason=reason)
    if rejected:
        report.emit()
        raise ConvertError("MuJoCo requires pre-decomposed convex collisions for " + ", ".join(rejected))
