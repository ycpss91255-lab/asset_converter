"""Command line entry for model and scene conversion.

Exit codes: 0 success, 1 conversion/validation failure (one-line message on
stderr, no traceback), 2 usage error.
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path
from typing import Sequence

from asset_converter.convert import ConvertError, convert_model
from asset_converter.frontends.scene_toml import load_scene
from asset_converter.scene_gazebo import emit_scene as emit_gazebo_scene

EXIT_OK = 0
EXIT_FAILED = 1
EXIT_USAGE = 2
_TARGETS = ("isaac", "gazebo", "mujoco")


class _Parser(argparse.ArgumentParser):
    def error(self, message: str):
        self.print_usage(sys.stderr)
        self.exit(EXIT_USAGE, f"{self.prog}: error: {message}\n")


def _package(value: str) -> tuple[str, str]:
    name, sep, path = value.partition("=")
    if not sep or not name or not path:
        raise argparse.ArgumentTypeError(
            f"--package expects NAME=PATH, got {value!r}"
        )
    return name, path


def _scene_stub(target, scene, output, packages):
    raise ConvertError(f"scene target {target} not implemented yet (#228/#229/#230)")


def _isaac_scene(scene, output, packages=None):
    from asset_converter.scene_isaac import emit_scene

    return emit_scene(scene, output)


def _gazebo_scene(scene, output, packages):
    return emit_gazebo_scene(scene, output)


def _mujoco_scene(scene, output, packages):
    from asset_converter.backends.mujoco_scene import convert_scene
    return convert_scene(scene, output, packages)


_SCENE_EMITTERS = {
    "isaac": _isaac_scene,
    "gazebo": _gazebo_scene,
    "mujoco": _mujoco_scene,
}


def _target_and_output(parser):
    parser.add_argument("--target", required=True, choices=_TARGETS,
                        help="simulator backend")
    parser.add_argument("-o", "--output", required=True, metavar="OUT",
                        help="output directory")


def _build_parser() -> argparse.ArgumentParser:
    parser = _Parser(prog="python -m asset_converter")
    sub = parser.add_subparsers(dest="command", required=True)
    m = sub.add_parser("model", help="convert a URDF or xacro model for the selected simulator")
    m.add_argument("urdf", help="robot .urdf, .urdf.xacro or .xacro file")
    _target_and_output(m)
    m.add_argument("--package", action="append", type=_package, default=[],
                   metavar="NAME=PATH",
                   help="root for package:// and $(find NAME), repeatable")
    m.add_argument("--xacro-arg", action="append", default=[], metavar="NAME:=VALUE",
                   help="override a xacro argument, repeatable")
    m.add_argument("--actuation", help="config/actuation.toml")
    m.add_argument("--sensors", help="config/sensors.toml")
    m.add_argument("--contact", help="config/contact.toml")
    m.add_argument("--variants", help="config/variants.toml (Isaac color variants)")
    m.add_argument("--strict", action="store_true",
                   help="fail before publishing output if any conversion loss is reported")
    s = sub.add_parser("scene", help="load a scene TOML for the selected simulator")
    s.add_argument("scene", help="scene TOML file")
    _target_and_output(s)
    s.add_argument("--package", action="append", type=_package, default=[],
                   metavar="NAME=PATH", help="package root for scene models, repeatable")
    return parser


def _model(args):
    xacro_args = {}
    for arg in args.xacro_arg:
        name, sep, value = arg.partition(":=")
        if not sep or not name:
            raise ConvertError(f"--xacro-arg expects NAME:=VALUE, got {arg!r}")
        xacro_args[name] = value
    return convert_model(
        args.target, args.urdf, args.output, packages=dict(args.package),
        contact=args.contact, actuation=args.actuation, sensors=args.sensors,
        variants=args.variants, strict=args.strict, xacro_args=xacro_args,
    )


def main(argv: Sequence[str] | None = None) -> int:
    parser = _build_parser()
    try:
        args = parser.parse_args(argv)
    except SystemExit as e:
        return e.code if isinstance(e.code, int) else EXIT_USAGE

    try:
        if args.command == "scene":
            base = Path(args.scene).absolute().parent
            packages = {name: base / root for name, root in args.package}
            scene = load_scene(args.scene, packages=packages)
            product = _SCENE_EMITTERS[args.target](scene, args.output, packages)
        else:
            product = _model(args)
    except (ValueError, OSError) as e:
        print(f"error: {e}", file=sys.stderr)
        return EXIT_FAILED
    print(product)
    return EXIT_OK


if __name__ == "__main__":
    sys.exit(main())
