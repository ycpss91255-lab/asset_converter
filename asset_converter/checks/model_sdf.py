"""Read an SDF model in the distro Python that owns the Gazebo bindings."""

import json
import sys
from importlib import import_module
from importlib.util import find_spec


def read(path):
    ionic = find_spec("sdformat15") is not None
    sdf = import_module("sdformat15" if ionic else "sdformat14")
    import_module("gz.math8" if ionic else "gz.math7")
    root = sdf.Root()
    error = None
    try:
        root.load(path, sdf.ParserConfig())
    except Exception as exc:
        # A broken pose graph can still have a readable model. Return both
        # the parser diagnostic and the quantities that could be checked.
        error = str(exc)
    model = root.model()
    if model is None:
        raise ValueError(error or f"no SDF model in {path}")

    links = {}
    for i in range(model.link_count()):
        link = model.link_by_index(i)
        matrix = link.inertial().mass_matrix()
        links[link.name()] = [matrix.mass(), [
            [matrix.ixx(), matrix.ixy(), matrix.ixz()],
            [matrix.ixy(), matrix.iyy(), matrix.iyz()],
            [matrix.ixz(), matrix.iyz(), matrix.izz()],
        ]]
    joints = {}
    for i in range(model.joint_count()):
        joint = model.joint_by_index(i)
        kind = joint.type().name.lower()
        if kind == "revolute":
            axis = joint.axis(0)
            if axis is not None and axis.lower() <= -1e16 and axis.upper() >= 1e16:
                kind = "continuous"
        joints[joint.name()] = kind
    return {"links": links, "joints": joints, "error": error}


if __name__ == "__main__":
    try:
        print(json.dumps(read(sys.argv[1]), allow_nan=False))
    except (ImportError, ValueError, RuntimeError) as exc:
        sys.exit(str(exc))
