"""Round-trip validation command. stdout is a single JSON report for CI."""

import json
import math
import os
import sys
import tempfile
import xml.etree.ElementTree as ET
from contextlib import contextmanager, redirect_stdout
from pathlib import Path

from asset_converter.backends import BACKENDS
from asset_converter.model import convert_model
from asset_converter.model_input import model_input


def register_validate(subparsers, package):
    parser = subparsers.add_parser("validate", help="compare converted physics with its source URDF")
    parser.add_argument("urdf", type=Path, help="robot .urdf or .xacro file")
    parser.add_argument("--target", choices=(*BACKENDS, "all"), default="all")
    parser.add_argument("--package", action="append", type=package, default=[], metavar="NAME=PATH")
    parser.add_argument("--actuation", help="config/actuation.toml")
    parser.add_argument("--sensors", help="config/sensors.toml")
    parser.add_argument("--sensor-root", type=Path, metavar="DIR",
                        help="resolve schema 1.1 sensor models under DIR")
    parser.add_argument("--contact", help="config/contact.toml")
    parser.set_defaults(handler=_run)


@contextmanager
def _conversion_diagnostics():
    # USD and its workers can log directly to fd 1, outside Python's streams.
    sys.stdout.flush()
    saved = os.dup(1)
    try:
        os.dup2(2, 1)
        with redirect_stdout(sys.stderr):
            yield
    finally:
        os.dup2(saved, 1)
        os.close(saved)


def _check(field, expected, actual, name=None):
    # Preserve strict JSON even if a native reader accepts NaN or infinity.
    if field in {"mass", "inertia_eigenvalues"}:
        for value in (expected, actual):
            if value is None:
                continue
            numbers = value if field == "inertia_eigenvalues" else (value,)
            if not all(math.isfinite(n) for n in numbers):
                raise ValueError(f"{name}: non-finite {field}: {value}")
    if actual is None or expected is None:
        ok = False
    elif field == "inertia_eigenvalues":
        ok = all(math.isclose(e, a, rel_tol=1e-6) for e, a in zip(expected, actual, strict=True))
    elif field == "mass":
        ok = math.isclose(expected, actual, rel_tol=1e-6)
    else:
        ok = expected == actual
    check = dict(field=field, expected=expected, actual=actual, ok=ok)
    if name is not None:
        check["name"] = name
    return check


def _compare(expected, actual):
    checks = [_check("link_count", len(expected.links), len(actual.links)),
              _check("joint_count", len(expected.joints), len(actual.joints))]
    for name in sorted(expected.joints.keys() | actual.joints.keys()):
        checks.append(_check("joint_type", expected.joints.get(name), actual.joints.get(name), name))
    for name in sorted(expected.links.keys() | actual.links.keys()):
        mass, moments = expected.links.get(name, (None, None))
        observed_mass, observed_moments = actual.links.get(name, (None, None))
        checks.append(_check("mass", mass, observed_mass, name))
        checks.append(_check("inertia_eigenvalues", moments, observed_moments, name))
    return checks


def _target_report(target, urdf, packages, out, args):
    from asset_converter.checks.model_physics import read_gazebo, read_isaac, read_mujoco
    from asset_converter.checks.urdf_physics import urdf_physics

    path = convert_model(target, urdf, out, packages=packages, actuation=args.actuation,
                         sensors=args.sensors, sensor_root=args.sensor_root, contact=args.contact)
    robot = ET.parse(urdf).getroot()
    try:
        expected, weld_names, root = urdf_physics(robot, target, args.sensors,
                                                  sensor_root=args.sensor_root)
    except (AttributeError, KeyError) as exc:
        raise ValueError(f"incomplete URDF physics in {urdf}: {exc}") from exc
    error = None
    if target == "gazebo":
        actual, error = read_gazebo(path)
    elif target == "mujoco":
        actual = read_mujoco(path, weld_names, root)
    else:
        actual = read_isaac(path)
    checks = _compare(expected, actual)
    report = {"checks": checks, "ok": error is None and all(check["ok"] for check in checks)}
    if error:
        report["error"] = error
    return report


def _failed(exc):
    return {"ok": False, "checks": [], "error": str(exc)}


def _run(args):
    targets = tuple(BACKENDS) if args.target == "all" else (args.target,)
    reports = {}
    try:
        with model_input(args.urdf, dict(args.package), None) as (urdf, packages):
            with tempfile.TemporaryDirectory(prefix="asset_validate_") as directory:
                for target in targets:
                    try:
                        with _conversion_diagnostics():
                            out = Path(directory) / target
                            reports[target] = _target_report(target, urdf, packages, out, args)
                    except (ValueError, OSError, RuntimeError, ImportError, ET.ParseError) as exc:
                        reports[target] = _failed(exc)
    except (ValueError, OSError) as exc:
        reports.update((target, _failed(exc)) for target in targets if target not in reports)

    for target, report in reports.items():
        failures = [c for c in report["checks"] if not c["ok"]]
        status = "PASS" if report["ok"] else "FAIL"
        print(f'{target} {status} ({len(report["checks"])} checks, {len(failures)} mismatches)',
              file=sys.stderr)
        for check in failures:
            print(f'  {check["field"]} {check.get("name", "")}: expected {check["expected"]}, '
                  f'got {check["actual"]}', file=sys.stderr)
        if "error" in report:
            print(report["error"], file=sys.stderr)
    print(json.dumps({"targets": reports}, allow_nan=False))
    return 0 if all(report["ok"] for report in reports.values()) else 1
