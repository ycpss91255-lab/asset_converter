"""Read physical quantities from the published USD, MJCF or SDF product."""

import json
import math
import subprocess
from pathlib import Path

import numpy as np

from asset_converter.checks.urdf_physics import Physics
from asset_converter.world_link import WORLD_LINK_NAME


def read_gazebo(path):
    worker = Path(__file__).with_name("model_sdf.py")
    proc = subprocess.run(["/usr/bin/python3", "-I", worker, path], capture_output=True, text=True)
    if proc.returncode:
        raise ValueError(proc.stderr.strip() or f"SDF reader exited {proc.returncode}")
    data = json.loads(proc.stdout)
    links = {name: (mass, np.linalg.eigvalsh(tensor).tolist())
             for name, (mass, tensor) in data["links"].items()}
    return Physics(links, data["joints"]), data["error"]


def read_isaac(path):
    from pxr import Usd, UsdGeom, UsdPhysics
    from asset_converter.drive import urdf_joint_name

    stage = Usd.Stage.Open(str(path))
    if stage is None:
        raise ValueError(f"cannot open USD stage {path}")
    kg = UsdPhysics.GetStageKilogramsPerUnit(stage)
    inertia_scale = kg * UsdGeom.GetStageMetersPerUnit(stage) ** 2
    result = Physics()
    for prim in stage.Traverse():
        if prim.HasAPI(UsdPhysics.RigidBodyAPI):
            name = prim.GetDisplayName() or prim.GetName()
            mass = UsdPhysics.MassAPI(prim)
            result.links[name] = (mass.GetMassAttr().Get() * kg,
                                  sorted(x * inertia_scale for x in mass.GetDiagonalInertiaAttr().Get()))
        if prim.IsA(UsdPhysics.Joint):
            if prim.IsA(UsdPhysics.RevoluteJoint):
                joint = UsdPhysics.RevoluteJoint(prim)
                bounded = any(math.isfinite(attr.Get()) for attr in
                              (joint.GetLowerLimitAttr(), joint.GetUpperLimitAttr()))
                kind = "revolute" if bounded else "continuous"
            elif prim.IsA(UsdPhysics.PrismaticJoint):
                kind = "prismatic"
            elif prim.IsA(UsdPhysics.FixedJoint):
                kind = "fixed"
            else:
                kind = prim.GetTypeName()
            result.joints[urdf_joint_name(prim)] = kind
    return result


def read_mujoco(path, weld_names, root):
    import mujoco

    model = mujoco.MjModel.from_xml_path(str(path))
    result = Physics()
    for i in range(1, model.nbody):  # Body zero is MuJoCo's implicit world.
        name = model.body(i).name
        result.links[name] = (float(model.body_mass[i]), sorted(model.body_inertia[i].tolist()))
        parent = model.body(int(model.body_parentid[i])).name
        if model.body_jntnum[i] == 0:
            # A weld has no name in MJCF. Only an exact match of both
            # endpoints identifies the corresponding source fixed joint.
            key = weld_names.get((parent, name), f"{parent} -> {name}")
            result.joints[key] = "fixed"
    for i in range(model.njnt):
        kind = model.jnt_type[i]
        child = model.body(int(model.jnt_bodyid[i])).name
        if kind == mujoco.mjtJoint.mjJNT_FREE:
            if root != WORLD_LINK_NAME and child == root:
                continue  # Converter-generated floating base.
            value = "floating"
        elif kind == mujoco.mjtJoint.mjJNT_SLIDE:
            value = "prismatic"
        elif kind == mujoco.mjtJoint.mjJNT_HINGE:
            value = "revolute" if model.jnt_limited[i] else "continuous"
        else:
            value = "ball"
        result.joints[model.joint(i).name or f"joint on {child}"] = value
    return result
