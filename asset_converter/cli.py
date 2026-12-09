"""Command line entry for model and scene conversion.

Exit codes: 0 success, 1 conversion/validation failure (one-line message on
stderr, no traceback), 2 usage error.
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path
from typing import Sequence

from asset_converter.backends import BACKENDS, get_backend
from asset_converter.convert import convert_model
from asset_converter.errors import ConvertError
from asset_converter.frontends.scene_toml import load_scene
from asset_converter.frontends.sensors import sensor_catalog
from asset_converter.validate import register_validate

EXIT_OK = 0
EXIT_FAILED = 1
EXIT_USAGE = 2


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


def _target_and_output(parser):
    parser.add_argument("--target", required=True, choices=tuple(BACKENDS),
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
    m.add_argument("--sensor-root", type=Path, metavar="DIR",
                   help="resolve schema 1.1 sensor models under DIR")
    m.add_argument("--contact", help="config/contact.toml")
    m.add_argument("--variants", help="config/variants.toml (Isaac color variants)")
    m.add_argument("--strict", action="store_true",
                   help="fail before publishing output if any conversion loss is reported")
    m.add_argument("--skip-unit-check", action="store_true",
                   help="skip mesh size and link mass plausibility checks and report the override")
    s = sub.add_parser("scene", help="load a scene TOML for the selected simulator")
    s.add_argument("scene", help="scene TOML file")
    _target_and_output(s)
    s.add_argument("--package", action="append", type=_package, default=[],
                   metavar="NAME=PATH", help="package root for scene models, repeatable")
    register_validate(sub, _package)
    return parser


def _model(args):
    xacro_args = {}
    for arg in args.xacro_arg:
        name, sep, value = arg.partition(":=")
        if not sep or not name:
            raise ConvertError(f"--xacro-arg expects NAME:=VALUE, got {arg!r}")
        xacro_args[name] = value
    with sensor_catalog(args.sensor_root):
        return convert_model(
            args.target, args.urdf, args.output, packages=dict(args.package),
            contact=args.contact, actuation=args.actuation, sensors=args.sensors,
            variants=args.variants, strict=args.strict, xacro_args=xacro_args,
            skip_unit_check=args.skip_unit_check,
        )


def main(argv: Sequence[str] | None = None) -> int:
    parser = _build_parser()
    try:
        args = parser.parse_args(argv)
    except SystemExit as e:
        return e.code if isinstance(e.code, int) else EXIT_USAGE

    try:
        if hasattr(args, "handler"):
            return args.handler(args)
        if args.command == "scene":
            base = Path(args.scene).absolute().parent
            packages = {name: base / root for name, root in args.package}
            scene = load_scene(args.scene, packages=packages)
            product = get_backend(args.target).emit_scene(scene, args.output, packages)
        else:
            product = _model(args)
    except (ValueError, OSError) as e:
        print(f"error: {e}", file=sys.stderr)
        return EXIT_FAILED
    print(product)
    return EXIT_OK


if __name__ == "__main__":
    sys.exit(main())
